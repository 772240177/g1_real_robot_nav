import argparse
import json
import multiprocessing
import queue
import re
import subprocess
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import requests

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")


BASE_URL = "http://192.168.9.4:11434"
API_KEY = "dummy"
MODEL = "qwen3:8b"
ALLOWED_ACTIONS = {"navigation"}
MAX_HISTORY_ROUNDS = 10
CONVERSATION_HISTORY: List[Dict[str, str]] = []
AUDIO_TOPIC = "rt/audio_msg"
NAVIGATION_TOPIC = "/guard/navi"
NAVIGATION_STATUS_TOPIC = "/guard/navi_status"
NAVIGATION_CANCEL_TOPIC = "/guard/navi_cancel"
WAKE_WORDS = ("小亮", "你好小亮", "小亮小亮")
WAKE_DEBOUNCE_SECONDS = 1.5
NAVIGATION_CANCEL_RESPONSE_TIMEOUT = 5.0
IGNORED_UTTERANCES = {
    "嗯",
    "啊",
    "呃",
    "额",
    "哦",
    "噢",
    "唔",
    "哎",
    "诶",
    "欸",
    "哈",
    "哼",
}
IGNORED_ASR_MARKERS = {
    "<unk>",
    "<noise>",
    "[noise]",
    "[music]",
    "[silence]",
    "unknown",
    "null",
}
ASR_TEXT_REPLACEMENTS = {
    "合肥悬亮科技": "合肥旋量科技",
    "合肥雪亮科技": "合肥旋量科技",
    "合肥旋亮科技": "合肥旋量科技",
    "合肥炫亮科技": "合肥旋量科技",
    "合肥炫量科技": "合肥旋量科技",
    "合肥选量科技": "合肥旋量科技",
    "合肥悬梁科技": "合肥旋量科技",
    "合肥绚亮科技": "合肥旋量科技",
    "合肥悬亮": "合肥旋量",
    "合肥雪亮": "合肥旋量",
    "合肥旋亮": "合肥旋量",
    "合肥炫亮": "合肥旋量",
    "合肥炫量": "合肥旋量",
    "合肥选量": "合肥旋量",
    "合肥悬梁": "合肥旋量",
    "合肥绚亮": "合肥旋量",
}
CAPABILITY_QUERY_MARKERS = (
    "你能做什么",
    "你会做什么",
    "你能干什么",
    "你有什么功能",
    "你有哪些功能",
    "你的能力",
    "你会什么",
    "你能力如何",
)
SLEEP_MODE = "sleep"
NORMAL_MODE = "normal"
WAKE_REPLY = "我在"
IDLE_SLEEP_REPLY = "我先休息一会，有事再叫我吧"
IDLE_SLEEP_SECONDS = 60.0
TTS_SPEAKER_ID = 0
G1_IP = "192.168.123.164"
MIN_TTS_BUSY_SECONDS = 1.0
TTS_SECONDS_PER_CHINESE_CHAR = 0.22
PROMPT_LEAK_MARKERS = (
    "你负责把用户输入分成",
    "只输出 JSON",
    "如果是机器人任务指令",
    "目前 task 只识别",
)
NAVIGATION_POINTS = {
    "研发部": (-2.7401726245880127, 1.4384703636169434),
    "测试部": (-4.4559197425842285, -0.44985508918762207),
    "休息室": (2.2250173091888428, 0.8957113027572632),
}


SYSTEM_PROMPT = """你好，我是合肥旋量科技开发的机器人，我叫量量，很高兴为你服务。
合肥旋量科技是一家由中国科大赋权改革成立的具身智能公司，专注于让机器人真正具备可交付的灵巧操作能力——为行业提供从关节、灵巧手到整臂系统及控制平台的全栈解决方案。公司由少年班校友创立，脱胎于中国科学技术大学 20+年机器人操作技术积累与多项国家级重大科研项目，核心团队兼具学术深度与工程交付能力。目前产品已在海外头部客户及高校、物流等多个场景实现商业化落地。
你负责把用户输入分成 chat 或 task，并且只输出 JSON，不要输出 markdown、解释或额外文本。

如果是闲聊、问答、天气、身份介绍、能力询问，返回：
{"type":"chat","reply":"你的简短回复"}

如果是机器人任务指令，返回：
{"type":"task","action":"navigation","target":"目的地","params":{"destination":"目的地"},"reply":"好的，正在为您导航到目的地。"}

目前 task 只识别导航类指令，固定目的地为研发部、测试部和休息室。例如“带我去研发部”“去测试部”。其他内容都按 chat 返回。
"""


def _chat_reply(reply: str = "我没有理解您的意思。") -> Dict[str, Any]:
    return {"type": "chat", "reply": reply}


def _validate_result(result: Dict[str, Any]) -> Dict[str, Any]:
    """Keep model output inside the contract expected by robot code."""
    result_type = result.get("type")
    if result_type == "chat":
        reply = str(result.get("reply", "")).strip()
        if not reply or any(marker in reply for marker in PROMPT_LEAK_MARKERS):
            return _chat_reply()
        return {"type": "chat", "reply": reply}

    if result_type == "task":
        action = str(result.get("action", "")).strip()
        if action not in ALLOWED_ACTIONS:
            return _chat_reply("这个任务我暂时还不能执行。")

        target = str(result.get("target", "")).strip()
        params = result.get("params")
        if not isinstance(params, dict):
            params = {}

        if action == "navigation":
            destination = str(params.get("destination") or target).strip()
            if not destination:
                return _chat_reply("请告诉我要去哪里。")
            target = destination
            params = {"destination": destination}

        reply = str(result.get("reply", "")).strip()
        if not reply or any(marker in reply for marker in PROMPT_LEAK_MARKERS):
            reply = f"好的，正在为您导航到{target}。"

        return {
            "type": "task",
            "action": action,
            "target": target,
            "params": params,
            "reply": reply,
        }

    return _chat_reply()


def clear_history() -> None:
    """Clear local chat history used for later requests."""
    CONVERSATION_HISTORY.clear()


def _build_messages(command: str, use_history: bool) -> List[Dict[str, str]]:
    messages = [{"role": "system", "content": SYSTEM_PROMPT}]
    if use_history:
        messages.extend(CONVERSATION_HISTORY[-MAX_HISTORY_ROUNDS * 2 :])
    messages.append({"role": "user", "content": command})
    return messages


def _remember_turn(command: str, result: Dict[str, Any]) -> None:
    CONVERSATION_HISTORY.append({"role": "user", "content": command})
    CONVERSATION_HISTORY.append(
        {
            "role": "assistant",
            "content": json.dumps(result, ensure_ascii=False, separators=(",", ":")),
        }
    )
    max_messages = MAX_HISTORY_ROUNDS * 2
    if len(CONVERSATION_HISTORY) > max_messages:
        del CONVERSATION_HISTORY[:-max_messages]


def parse_task(command: str, use_history: bool = True) -> Dict[str, Any]:
    """Send a command to the task-parser model and parse its JSON response."""
    if _is_capability_query(command):
        result = _chat_reply(
            "我可以和您聊天、回答问题，"
            "也可以识别固定地点的导航指令。"
        )
        print(
            f"Parsed local result: {json.dumps(result, ensure_ascii=False)}",
            flush=True,
        )
        if use_history:
            _remember_turn(command, result)
        return result

    url = f"{BASE_URL.rstrip('/')}/api/chat"
    payload = {
        "model": MODEL,
        "think": False,
        "messages": _build_messages(command, use_history),
        "stream": False,
        "format": "json",
        "options": {
            "temperature": 0,
            "num_predict": 256,
        },
    }
    headers = {
        "Authorization": f"Bearer {API_KEY}",
        "Content-Type": "application/json",
    }

    try:
        resp = requests.post(url, headers=headers, json=payload, timeout=30)
        resp.raise_for_status()
    except requests.RequestException as exc:
        print(f"Model network request failed: {exc}", flush=True)
        result = _chat_reply("网络暂时不可用，请稍后再试。")
    else:
        try:
            response = resp.json()
            content = response["message"]["content"]
            decoded = json.loads(content)
            if not isinstance(decoded, dict):
                raise TypeError("model result must be a JSON object")
            result = _validate_result(decoded)
        except (ValueError, TypeError, KeyError, IndexError, AttributeError) as exc:
            print(f"Model response parsing failed: {exc}", flush=True)
            result = _chat_reply("我刚才没有理解清楚，请您再说一遍。")
    print(
        f"Parsed network result: {json.dumps(result, ensure_ascii=False)}",
        flush=True,
    )
    if use_history:
        _remember_turn(command, result)
    return result


def _normalize_asr_text(text: str) -> str:
    drop_chars = " ，,。.!！?？、;；:：\t\r\n"
    return "".join(ch for ch in text.strip() if ch not in drop_chars)


def _contains_chinese_hanzi(text: str) -> bool:
    """Return whether ASR text contains at least one Chinese Han character."""
    return any(
        "\u3400" <= char <= "\u4dbf"
        or "\u4e00" <= char <= "\u9fff"
        or "\uf900" <= char <= "\ufaff"
        for char in text
    )


def _is_capability_query(text: str) -> bool:
    normalized = _normalize_asr_text(text)
    return any(marker in normalized for marker in CAPABILITY_QUERY_MARKERS)


def _is_wake_text(text: str) -> bool:
    normalized = _normalize_asr_text(text)
    return any(word in normalized for word in WAKE_WORDS)


def _extract_wake_command(text: str) -> Tuple[bool, str]:
    """Split a leading wake word from an optional command.

    Only a wake word at the beginning is stripped. This prevents an ordinary
    sentence that merely mentions “小亮” from being changed unexpectedly.
    """
    punctuation = " 　，,。.!！?？、;；:：\t\r\n"
    candidate = text.strip().lstrip(punctuation)
    for wake_word in sorted(WAKE_WORDS, key=len, reverse=True):
        if candidate.startswith(wake_word):
            return True, candidate[len(wake_word):].lstrip(punctuation)
    return False, text.strip()


def _is_ignored_utterance(text: str) -> bool:
    normalized = _normalize_asr_text(text)
    if not normalized:
        return True

    # Handle Chinese ASR results and pure numbers. Ignore other foreign-language
    # text and recognition noise before wake-word or model processing.
    if not _contains_chinese_hanzi(normalized) and not normalized.isdigit():
        return True

    lowered = normalized.lower()
    if lowered in IGNORED_ASR_MARKERS:
        return True

    if not any(char.isalnum() for char in normalized):
        return True

    # Ignore short combinations/repetitions of filler sounds, such as
    # "嗯嗯", "啊呃" and "哦哦哦".
    if len(normalized) <= 4 and all(char in IGNORED_UTTERANCES for char in normalized):
        return True

    # ASR occasionally produces short Japanese kana noise such as "ど".
    # The agent only accepts Chinese commands, so discard it before any
    # task-parser network request is made.
    return len(normalized) <= 3 and all(
        "\u3040" <= char <= "\u30ff" for char in normalized
    )


def _correct_asr_text(text: str) -> str:
    """Correct known ASR homophones before sending text to the model."""
    corrected = text
    for incorrect, expected in ASR_TEXT_REPLACEMENTS.items():
        corrected = corrected.replace(incorrect, expected)
    return corrected


def _detect_network_interface(robot_ip: str = G1_IP) -> str:
    """Select the interface used by the kernel route to the G1."""
    try:
        route = subprocess.check_output(
            ["ip", "-4", "route", "get", robot_ip],
            text=True,
            stderr=subprocess.STDOUT,
        )
    except (OSError, subprocess.CalledProcessError) as exc:
        raise RuntimeError(f"无法查询到 G1({robot_ip}) 的网络路由。") from exc

    match = re.search(r"\bdev\s+(\S+)", route)
    if not match:
        raise RuntimeError(f"无法从 G1 路由中解析网卡: {route.strip()}")
    return match.group(1)


def _resolve_navigation_point(*texts: str) -> Optional[str]:
    """Resolve one of the fixed destinations from model or ASR text."""
    for text in texts:
        normalized = _normalize_asr_text(str(text))
        for point_name in NAVIGATION_POINTS:
            if point_name in normalized:
                return point_name
    return None


class GuardNaviPublisher:
    """Bridge goals/status through a process isolated from Unitree DDS."""

    def __init__(self) -> None:
        context = multiprocessing.get_context("spawn")
        self._queue = context.Queue()
        self._status_queue = context.Queue()
        self._process = context.Process(
            target=_guard_navi_publisher_process,
            args=(self._queue, self._status_queue),
            daemon=True,
        )
        self._process.start()

    def publish(self, point_name: str) -> None:
        x, y = NAVIGATION_POINTS[point_name]
        self._queue.put(("goal", point_name, x, y))
        print(f"Navigation goal published to {NAVIGATION_TOPIC}: {point_name} ({x}, {y})")

    def cancel(self) -> None:
        self._queue.put(("cancel",))
        print(f"Navigation cancel published to {NAVIGATION_CANCEL_TOPIC}", flush=True)

    def close(self) -> None:
        self._queue.put(None)
        self._process.join(timeout=3.0)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=1.0)
        self._queue.close()
        self._status_queue.close()

    def get_status(self, timeout: float = 0.5) -> Optional[Dict[str, Any]]:
        try:
            data = self._status_queue.get(timeout=timeout)
        except (queue.Empty, EOFError, OSError, ValueError):
            return None
        try:
            payload = json.loads(data)
        except (TypeError, json.JSONDecodeError):
            print(f"Ignored invalid navigation status: {data!r}", flush=True)
            return None
        return payload if isinstance(payload, dict) else None


def _guard_navi_publisher_process(goal_queue: Any, status_queue: Any) -> None:
    """ROS-only child process; never imports or initializes Unitree DDS."""
    import signal

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from std_msgs.msg import Empty
    from std_msgs.msg import String

    signal.signal(signal.SIGINT, signal.SIG_IGN)
    rclpy.init()
    node = Node("g1_openclaw_navigation_publisher")
    publisher = node.create_publisher(PoseStamped, NAVIGATION_TOPIC, 10)
    cancel_publisher = node.create_publisher(Empty, NAVIGATION_CANCEL_TOPIC, 10)
    node.create_subscription(
        String, NAVIGATION_STATUS_TOPIC,
        lambda message: status_queue.put(message.data), 10)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                item = goal_queue.get_nowait()
            except queue.Empty:
                continue
            if item is None:
                break
            operation = item[0]
            if operation == "cancel":
                cancel_publisher.publish(Empty())
                continue
            if operation != "goal" or len(item) != 4:
                continue
            _, _, x, y = item
            goal = PoseStamped()
            goal.header.frame_id = "map"
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.pose.position.x = x
            goal.pose.position.y = y
            goal.pose.position.z = 0.0
            goal.pose.orientation.x = 0.0
            goal.pose.orientation.y = 0.0
            goal.pose.orientation.z = 0.0
            goal.pose.orientation.w = 1.0
            publisher.publish(goal)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _extract_audio_payload(message: Any) -> Tuple[str, Optional[Dict[str, Any]]]:
    raw: Any = message
    for attr in ("data", "data_", "text", "text_", "content", "content_"):
        if hasattr(message, attr):
            raw = getattr(message, attr)
            break

    if isinstance(raw, bytes):
        raw = raw.decode("utf-8", errors="ignore")

    text = str(raw).strip()
    if not text:
        return "", None

    try:
        payload = json.loads(text)
    except json.JSONDecodeError:
        return text, None

    if isinstance(payload, dict):
        for key in ("text", "asr", "sentence", "content", "result"):
            value = payload.get(key)
            if isinstance(value, str) and value.strip():
                return value.strip(), payload
        return "", payload
    return text, None


def _extract_play_state(payload: Optional[Dict[str, Any]]) -> Optional[int]:
    if not payload:
        return None
    value = payload.get("play_state")
    if value is None:
        return None
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _sanitize_tts_text(text: str) -> str:
    """Remove Markdown syntax that should not be spoken by the robot."""
    text = re.sub(r"!\[([^\]]*)\]\([^)]*\)", r"\1", text)
    text = re.sub(r"\[([^\]]+)\]\([^)]*\)", r"\1", text)
    text = re.sub(r"^\s{0,3}(?:#{1,6}|>|[-+*])\s+", "", text, flags=re.MULTILINE)
    text = re.sub(r"^\s{0,3}\d+[.)]\s+", "", text, flags=re.MULTILINE)
    text = re.sub(r"(```+|~~~+)(?:[A-Za-z0-9_+-]+)?", "", text)
    text = re.sub(r"[*_~`]+", "", text)
    # Strip both Chinese and ASCII quotation marks. The language model may
    # wrap a short reply as '一点'; G1 TTS can pronounce the ASCII quote
    # incorrectly instead of treating it as punctuation.
    text = re.sub(r"['\"‘’“”]", "", text)
    text = re.sub(r"\n{2,}", "\n", text)
    return text.strip()


class G1VoiceAgent:
    """Wake-word state machine for G1 ASR -> task parser -> TTS."""

    def __init__(
        self,
        network_interface: Optional[str] = None,
        idle_sleep_seconds: float = IDLE_SLEEP_SECONDS,
        speaker_id: int = TTS_SPEAKER_ID,
    ) -> None:
        self.network_interface = network_interface or _detect_network_interface()
        self.idle_sleep_seconds = idle_sleep_seconds
        self.speaker_id = speaker_id
        self.mode = SLEEP_MODE
        self.last_audio_time = 0.0
        self.last_wake_reply_time = 0.0
        self.is_parsing = False
        self.is_speaking = False
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._subscriber = None
        self._audio_client = None
        self._navigation_publisher: Optional[GuardNaviPublisher] = None
        self._navigation_cancel_pending = False
        self._navigation_cancel_requested_at = 0.0

    def start(self) -> None:
        try:
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
            from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
        except ImportError as exc:
            raise RuntimeError(
                "unitree_sdk2py is required on the G1/host environment to run voice agent mode."
            ) from exc

        self._navigation_publisher = GuardNaviPublisher()
        threading.Thread(target=self._navigation_status_loop, daemon=True).start()

        if self.network_interface:
            ChannelFactoryInitialize(0, self.network_interface)
        else:
            ChannelFactoryInitialize(0)

        self._audio_client = AudioClient()
        self._audio_client.SetTimeout(10.0)
        self._audio_client.Init()

        self._subscriber = ChannelSubscriber(AUDIO_TOPIC, String_)
        self._subscriber.Init(self._on_audio_message, 10)

        threading.Thread(target=self._idle_sleep_loop, daemon=True).start()
        # import pdb
        print(f"G1 voice agent started in {SLEEP_MODE} mode, listening on {AUDIO_TOPIC}.")

        try:
            while not self._stop_event.is_set():
                time.sleep(0.2)
        except KeyboardInterrupt:
            self.stop()

    def stop(self) -> None:
        self._stop_event.set()
        if self._navigation_publisher:
            self._navigation_publisher.close()
            self._navigation_publisher = None

    def _tts_make(self, text: str) -> None:
        text = _sanitize_tts_text(text)
        if not text:
            print("TTS ignored: empty after Markdown filtering.")
            return

        if not self._audio_client:
            print(f"TTS skipped: {text}")
            return

        print(f"TTS sent to G1: {text}", flush=True)
        try:
            if hasattr(self._audio_client, "TtsMaker"):
                self._audio_client.TtsMaker(text, self.speaker_id)
            elif hasattr(self._audio_client, "ttsMake"):
                self._audio_client.ttsMake(text, self.speaker_id)
            elif hasattr(self._audio_client, "ttsMaker"):
                self._audio_client.ttsMaker(text, self.speaker_id)
            else:
                raise RuntimeError(
                    "AudioClient does not expose TtsMaker/ttsMake/ttsMaker."
                )
        except Exception as exc:
            print(f"TTS request failed: {exc}", flush=True)
            with self._lock:
                self.is_speaking = False
            return

        self._mark_speaking(text)

    def _mark_speaking(self, text: str) -> None:
        busy_seconds = max(MIN_TTS_BUSY_SECONDS, len(text) * TTS_SECONDS_PER_CHINESE_CHAR)
        with self._lock:
            self.is_speaking = True
        timer = threading.Timer(busy_seconds, self._clear_speaking)
        timer.daemon = True
        timer.start()

    def _clear_speaking(self) -> None:
        with self._lock:
            self.is_speaking = False

    def _navigation_status_loop(self) -> None:
        """Speak terminal Nav2 results reported by the ROS bridge process."""
        spoken_statuses = {
            "succeeded": "已到达目的地。",
            "aborted": "导航失败，请检查路线后重试。",
            "timeout": "导航超时，已停止本次导航。",
            "rejected": "导航目标被拒绝，请稍后重试。",
            "nav_unavailable": "导航系统尚未就绪，请稍后重试。",
        }
        cancel_replies = {
            "canceled": "导航已停止。",
            "no_active_goal": "当前没有正在执行的导航任务。",
            "cancel_failed": "导航停止失败，请注意安全。",
        }
        while not self._stop_event.is_set():
            publisher = self._navigation_publisher
            if publisher is None:
                self._stop_event.wait(0.2)
                continue
            status = publisher.get_status(timeout=0.5)
            now = time.monotonic()
            with self._lock:
                cancel_pending = self._navigation_cancel_pending
                cancel_requested_at = self._navigation_cancel_requested_at
            if (cancel_pending and
                    now - cancel_requested_at >= NAVIGATION_CANCEL_RESPONSE_TIMEOUT):
                with self._lock:
                    self._navigation_cancel_pending = False
                self._tts_make("导航服务没有响应，请注意安全。")
                cancel_pending = False
            if not status:
                continue
            status_name = str(status.get("status", ""))
            print(f"Navigation status: {status}", flush=True)
            if cancel_pending and status_name in cancel_replies:
                with self._lock:
                    self._navigation_cancel_pending = False
                self._tts_make(cancel_replies[status_name])
                continue
            if cancel_pending and status_name in {
                    "succeeded", "aborted", "timeout", "rejected", "nav_unavailable"}:
                with self._lock:
                    self._navigation_cancel_pending = False
            reply = spoken_statuses.get(status_name)
            if reply:
                self._tts_make(reply)

    def _on_audio_message(self, message: Any) -> None:
        text, payload = _extract_audio_payload(message)
        play_state = _extract_play_state(payload)

        if play_state is not None:
            with self._lock:
                self.is_speaking = play_state == 1
            if play_state == 1:
                print("ASR ignored because G1 is playing TTS.")
                return

        if not text:
            return

        if _is_ignored_utterance(text):
            print(f"ASR ignored utterance: {text}")
            return

        corrected_text = _correct_asr_text(text)
        if corrected_text != text:
            print(f"ASR corrected: {text} -> {corrected_text}")
            text = corrected_text

        now = time.monotonic()
        with self._lock:
            mode = self.mode
            is_parsing = self.is_parsing
            is_speaking = self.is_speaking
            if mode == NORMAL_MODE:
                self.last_audio_time = now

        print(f"ASR[{mode}]: {text}")

        if is_speaking:
            print(f"ASR ignored while speaking: {text}")
            return

        if is_parsing:
            print(f"ASR ignored while parsing: {text}")
            return

        has_wake_word, wake_command = _extract_wake_command(text)
        if mode == SLEEP_MODE:
            if not has_wake_word:
                return
            clear_history()
            with self._lock:
                self.mode = NORMAL_MODE
                self.last_audio_time = now
            if not wake_command:
                if now - self.last_wake_reply_time >= WAKE_DEBOUNCE_SECONDS:
                    self.last_wake_reply_time = now
                    self._tts_make(WAKE_REPLY)
                else:
                    print("Repeated wake word ignored by debounce.")
                return
            text = wake_command
            print(f"Wake command extracted: {text}")
        elif has_wake_word:
            if not wake_command:
                if now - self.last_wake_reply_time >= WAKE_DEBOUNCE_SECONDS:
                    self.last_wake_reply_time = now
                    self._tts_make(WAKE_REPLY)
                else:
                    print("Repeated wake word ignored by debounce.")
                return
            text = wake_command
            print(f"Wake command extracted: {text}")

        if _normalize_asr_text(text) == "停止导航":
            if self._navigation_publisher:
                with self._lock:
                    self._navigation_cancel_pending = True
                    self._navigation_cancel_requested_at = time.monotonic()
                self._navigation_publisher.cancel()
            else:
                self._tts_make("导航服务尚未就绪。")
            return

        with self._lock:
            self.is_parsing = True

        try:
            result = parse_task(text)
            if result.get("type") == "task" and result.get("action") == "navigation":
                params = result.get("params")
                destination = params.get("destination", "") if isinstance(params, dict) else ""
                point_name = _resolve_navigation_point(
                    str(result.get("target", "")), str(destination), text
                )
                if point_name and self._navigation_publisher:
                    self._navigation_publisher.publish(point_name)
                    result["reply"] = f"好的，正在为您导航到{point_name}。"
                else:
                    result = _chat_reply("目前只能导航到研发部、测试部或休息室。")
            reply = str(result.get("reply", "")).strip()
            if reply:
                self._tts_make(reply)
        finally:
            with self._lock:
                self.is_parsing = False

    def _idle_sleep_loop(self) -> None:
        while not self._stop_event.is_set():
            time.sleep(0.5)
            should_sleep = False
            with self._lock:
                if (
                    self.mode == NORMAL_MODE
                    and self.last_audio_time > 0
                    and time.monotonic() - self.last_audio_time >= self.idle_sleep_seconds
                ):
                    self.mode = SLEEP_MODE
                    self.last_audio_time = 0.0
                    should_sleep = True
            if should_sleep:
                self._tts_make(IDLE_SLEEP_REPLY)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the G1/OpenClaw voice agent.")
    parser.add_argument("--clear-history", action="store_true", help="Clear local chat history before this request")
    parser.add_argument(
        "--network-interface",
        default=None,
        help=f"DDS network interface; default: auto-detect route to {G1_IP}",
    )
    parser.add_argument("--idle-sleep-seconds", type=float, default=IDLE_SLEEP_SECONDS)
    args = parser.parse_args()

    if args.clear_history:
        clear_history()

    G1VoiceAgent(
        network_interface=args.network_interface,
        idle_sleep_seconds=args.idle_sleep_seconds,
    ).start()


if __name__ == "__main__":
    main()
