"""The single definition of the forbidden-word detectors (robot-specific / sensor-specific words).

ROBOT_WORDS is empty in the public repository: the tool carries nothing that belongs to one
particular robot, so there is no private name to look for here. In a private checkout, list
the names of your own robot, its parts and its project; the guard tests then fail whenever
one of them shows up in the tool or in a tracked file.
"""
import re

ROBOT_WORDS: tuple[str, ...] = ()
SENSOR_WORDS = ("mid360", "mid-360")


def find_words(text: str, words: tuple[str, ...]) -> list[str]:
    """Those of `words` found in `text`, in the order of `words`: an ASCII word matches in any case but not inside a longer run of letters; any other word matches as a lower-cased substring."""
    low = text.lower()
    out = []
    for w in words:
        if w.isascii():
            found = re.search(r"(?<![A-Za-z])" + re.escape(w) + r"(?![A-Za-z])", text, re.I)
        else:
            found = w.lower() in low
        if found:
            out.append(w)
    return out


def private_words(text: str) -> list[str]:
    return find_words(text, ROBOT_WORDS)


def sensor_words(text: str) -> list[str]:
    return find_words(text, SENSOR_WORDS)
