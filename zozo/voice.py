"""Voice commands: "Hey Zozo, go to software wing".

Interpreter  - turns text into a command (wake word, place names, stop, where). Testable without a mic.
VoiceListener - microphone + speech recognition (SpeechRecognition, Google web service, needs internet).
apply()      - carries the command out in the simulation (go = A* shortest path).
"""
import os
import re
from dataclasses import dataclass
from . import config as C

WAKE_RE = re.compile(r"\b(?:hey|hi|hello|ok|okay|a)\s+(?:zo\s?zo|zoo\s?zoo|zozu|zozzo|zoso|jo\s?jo|joe\s?joe|so\s?so)\b")
STOP_RE = re.compile(r"\b(?:stop|halt|wait|cancel|freeze|abort|stay|hold on)\b")
WHERE_RE = re.compile(r"\bwhere\b")
SPIN_RE = re.compile(r"\b(?:spin|rotate|twirl|turn around|show yourself)\b")
PLACE_RE = {
    "entrance": re.compile(r"\b(?:entrance|entry|door|gate|exit|home|start(?:ing)? point)\b"),
    "software": re.compile(r"\bsoft\s?ware\b"),
    "hardware": re.compile(r"\bhard\s?ware\b"),
    "mechanical": re.compile(r"\bmechanic(?:al|s)?\b"),
    "admin": re.compile(r"\badmin(?:istration)?\b"),
    "workstation": re.compile(r"\bwork\s?stations?\b"),
    "soldering": re.compile(r"\bsolder(?:ing|s)?\b"),
}
LANGUAGE = os.environ.get("ZOZO_LANG", "en-IN")   # speech recognition language


@dataclass
class Command:
    kind: str            # go, stop, where, listening, unknown
    place: str = None
    heard: str = ""


def _norm(text):
    return re.sub(r"\s+", " ", re.sub(r"[^a-z0-9 ]", " ", text.lower())).strip()


class Interpreter:
    def __init__(self, window=6.0, require_wake=True):
        self.window, self.require_wake, self.awake_until = window, require_wake, -1e9

    def interpret(self, text, now):
        """Return a Command, or None if the text should be ignored (no wake word)."""
        t = _norm(text)
        m = WAKE_RE.search(t)
        if m:
            rest = t[m.end():].strip()
        elif self.require_wake and now > self.awake_until:
            return None
        else:
            rest = t
        if m and not rest:                        # only "Hey Zozo": the command may follow next
            self.awake_until = now + self.window
            return Command("listening", heard=text)
        self.awake_until = 0.0
        if STOP_RE.search(rest):
            return Command("stop", heard=text)
        if WHERE_RE.search(rest):
            return Command("where", heard=text)
        if SPIN_RE.search(rest):
            return Command("spin", heard=text)
        hits = [(h.start(), name) for name, rx in PLACE_RE.items() for h in rx.finditer(rest)]
        if hits:
            return Command("go", max(hits)[1], text)   # last place mentioned wins
        return Command("unknown", heard=text)


def apply(sim, cmd):
    """Carry out a command. Returns a short reply to show on screen."""
    if cmd.kind == "listening":
        sim.emote("listening", Interpreter().window)
        return "Yes? Tell me where to go."
    if cmd.kind == "go":
        sim.goto(cmd.place)
        return f"Going to {C.LABELS[cmd.place]}"
    if cmd.kind == "spin":
        sim.spin()
        return "Spinning. Say stop when you are done."
    if cmd.kind == "stop":
        sim.stop()
        return "Stopping"
    if cmd.kind == "where":
        return f"I am near {sim.location_name()}"
    sim.emote("confused", 2.5)
    return f'Sorry, I did not understand "{cmd.heard.strip()}"'


class VoiceListener:
    """Listens in the background and puts recognised text into `out` (a queue)."""

    def __init__(self, out):
        self.out, self.error, self.on, self._stop = out, "", False, None

    def start(self):
        try:
            import speech_recognition as sr
        except ImportError:
            self.error = "SpeechRecognition not installed"
            return False
        try:
            mic = sr.Microphone()
            rec = sr.Recognizer()
            rec.dynamic_energy_threshold = True
            with mic as source:
                rec.adjust_for_ambient_noise(source, duration=1)
        except Exception as e:                    # no PyAudio, no microphone, ...
            self.error = f"no microphone ({type(e).__name__})"
            return False

        def heard(recognizer, audio):
            try:
                self.out.put(recognizer.recognize_google(audio, language=LANGUAGE))
                self.error = ""
            except sr.UnknownValueError:
                pass
            except sr.RequestError:
                self.error = "speech service unreachable (needs internet)"

        self._stop = rec.listen_in_background(mic, heard, phrase_time_limit=7)
        self.on = True
        return True
