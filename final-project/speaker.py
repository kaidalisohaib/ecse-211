#!/usr/bin/env python3
"""
Interface for the portable "hamburger" speaker (3.5 mm / USB / Bluetooth audio output).

Manages downloaded audio files in `final-project/music/` and plays/stops them
using standard system audio players (aplay, mpg123, ffplay, cvlc, paplay) with
no required third-party Python dependencies.
"""
from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
MUSIC_DIR = os.path.join(HERE, "music")
SUPPORTED_EXTS = (".wav", ".mp3", ".ogg", ".flac", ".m4a", ".aac", ".opus")
MAX_UPLOAD_BYTES = 50 * 1024 * 1024


def ensure_music_dir() -> str:
    """Ensure the `music/` folder exists and return its path."""
    os.makedirs(MUSIC_DIR, exist_ok=True)
    return MUSIC_DIR


def sanitize_filename(name: str) -> str:
    """Return a safe basename for an uploaded audio file or raise ValueError."""
    base = os.path.basename(str(name or "").replace("\\", "/")).strip()
    if not base or base in (".", ".."):
        raise ValueError("missing filename")
    stem, ext = os.path.splitext(base)
    ext_low = ext.lower()
    if ext_low not in SUPPORTED_EXTS:
        raise ValueError(
            f"unsupported audio format {ext or '(none)'}; "
            f"use one of {', '.join(SUPPORTED_EXTS)}"
        )
    clean_stem = re.sub(r"[^A-Za-z0-9._ -]+", "_", stem).strip(" .")
    if not clean_stem:
        clean_stem = "track"
    return clean_stem + ext_low


def _has_python_module(mod: str) -> bool:
    try:
        __import__(mod)
        return True
    except Exception:
        return False


def _pick_backend(path: str, loop: bool):
    """Return (backend_name, cmd_list, native_loop) for `path`, or (None, None, False)."""
    ext = os.path.splitext(path)[1].lower()

    if ext == ".mp3":
        if shutil.which("mpg123"):
            cmd = ["mpg123", "-q"]
            if loop:
                cmd += ["--loop", "-1"]
            cmd.append(path)
            return "mpg123", cmd, True
        if shutil.which("ffplay"):
            cmd = ["ffplay", "-nodisp", "-autoexit", "-loglevel", "error"]
            if loop:
                cmd += ["-loop", "0"]
            cmd.append(path)
            return "ffplay", cmd, True
        if shutil.which("cvlc"):
            cmd = ["cvlc", "--play-and-exit", "--intf", "dummy", "--quiet"]
            if loop:
                cmd.append("--loop")
            cmd.append(path)
            return "cvlc", cmd, True

    elif ext == ".wav":
        if shutil.which("aplay"):
            return "aplay", ["aplay", "-q", path], False
        if shutil.which("paplay"):
            return "paplay", ["paplay", path], False
        if shutil.which("ffplay"):
            cmd = ["ffplay", "-nodisp", "-autoexit", "-loglevel", "error"]
            if loop:
                cmd += ["-loop", "0"]
            cmd.append(path)
            return "ffplay", cmd, True
        if shutil.which("cvlc"):
            cmd = ["cvlc", "--play-and-exit", "--intf", "dummy", "--quiet"]
            if loop:
                cmd.append("--loop")
            cmd.append(path)
            return "cvlc", cmd, True

    else:
        if shutil.which("ffplay"):
            cmd = ["ffplay", "-nodisp", "-autoexit", "-loglevel", "error"]
            if loop:
                cmd += ["-loop", "0"]
            cmd.append(path)
            return "ffplay", cmd, True
        if shutil.which("cvlc"):
            cmd = ["cvlc", "--play-and-exit", "--intf", "dummy", "--quiet"]
            if loop:
                cmd.append("--loop")
            cmd.append(path)
            return "cvlc", cmd, True
        if ext in (".ogg", ".flac") and shutil.which("paplay"):
            return "paplay", ["paplay", path], False

    if _has_python_module("pygame"):
        code = (
            "import sys, time, pygame; "
            "pygame.mixer.init(); "
            "pygame.mixer.music.load(sys.argv[1]); "
            "pygame.mixer.music.play(-1 if sys.argv[2] == '1' else 0); "
            "\nwhile pygame.mixer.music.get_busy(): time.sleep(0.2)"
        )
        return "pygame", [sys.executable, "-c", code, path, "1" if loop else "0"], True

    if ext == ".wav" and _has_python_module("simpleaudio"):
        code = (
            "import sys, simpleaudio as sa; "
            "sa.WaveObject.from_wave_file(sys.argv[1]).play().wait_done()"
        )
        return "simpleaudio", [sys.executable, "-c", code, path], False

    return None, None, False


class Speaker:
    """Controls music playback through the connected hamburger speaker."""

    def __init__(self, music_dir: str = MUSIC_DIR):
        self.music_dir = music_dir
        os.makedirs(self.music_dir, exist_ok=True)
        self._lock = threading.RLock()
        self._proc: subprocess.Popen | None = None
        self._gen = 0
        self._playing = False
        self._track: str | None = None
        self._loop = True
        self._volume = 80
        self._backend: str | None = None
        self._error: str | None = None

    def list_tracks(self) -> list[str]:
        os.makedirs(self.music_dir, exist_ok=True)
        tracks = []
        try:
            for entry in os.listdir(self.music_dir):
                full = os.path.join(self.music_dir, entry)
                if os.path.isfile(full) and os.path.splitext(entry)[1].lower() in SUPPORTED_EXTS:
                    tracks.append(entry)
        except OSError:
            return []
        return sorted(tracks, key=str.lower)

    def save_track(self, filename: str, data: bytes) -> str:
        if not data:
            raise ValueError("empty audio file")
        if len(data) > MAX_UPLOAD_BYTES:
            raise ValueError("audio file exceeds 50 MB limit")
        clean = sanitize_filename(filename)
        os.makedirs(self.music_dir, exist_ok=True)
        dest = os.path.join(self.music_dir, clean)
        with open(dest, "wb") as f:
            f.write(data)
        with self._lock:
            if self._track is None:
                self._track = clean
            self._error = None
        return clean

    def select_track(self, track: str) -> dict:
        tracks = self.list_tracks()
        if track not in tracks:
            return {"ok": False, "error": f"track {track!r} not found in music/"}
        with self._lock:
            was_playing = self._playing
            self._track = track
            self._error = None
        if was_playing:
            return self.play(track=track)
        return {"ok": True, "speaker": self.status()}

    def play(self, track: str | None = None, loop: bool | None = None) -> dict:
        tracks = self.list_tracks()
        with self._lock:
            if loop is not None:
                self._loop = bool(loop)
            chosen = track or self._track
            if not chosen or chosen not in tracks:
                chosen = tracks[0] if tracks else None
            if not chosen:
                self._playing = False
                self._error = "No audio files in music/ yet. Upload or drop a .wav/.mp3 file first."
                return {"ok": False, "error": self._error, "speaker": self.status()}

            path = os.path.join(self.music_dir, chosen)
            backend, cmd, native_loop = _pick_backend(path, self._loop)
            if not cmd:
                ext = os.path.splitext(chosen)[1].lower()
                self._playing = False
                self._error = (
                    f"No audio player found for {ext} "
                    "(install mpg123 or ffmpeg, or use a .wav file with aplay)."
                )
                return {"ok": False, "error": self._error, "speaker": self.status()}

            self._stop_locked()
            self._gen += 1
            gen = self._gen
            self._track = chosen
            self._backend = backend
            self._playing = True
            self._error = None
            want_loop = self._loop

        t = threading.Thread(
            target=self._run_loop,
            args=(gen, cmd, want_loop and not native_loop),
            daemon=True,
        )
        t.start()
        return {"ok": True, "speaker": self.status()}

    def _run_loop(self, gen: int, cmd: list[str], repeat_in_thread: bool):
        while True:
            with self._lock:
                if self._gen != gen or not self._playing:
                    return
                try:
                    proc = subprocess.Popen(
                        cmd,
                        stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.PIPE,
                    )
                    self._proc = proc
                except OSError as e:
                    self._playing = False
                    self._proc = None
                    self._error = f"failed to start {cmd[0]}: {e}"
                    return

            _, err = proc.communicate()
            rc = proc.returncode

            with self._lock:
                if self._proc is proc:
                    self._proc = None
                if self._gen != gen or not self._playing:
                    return
                if rc not in (0, None):
                    msg = (err or b"").decode(errors="replace").strip().splitlines()
                    detail = msg[-1] if msg else f"exit code {rc}"
                    self._playing = False
                    self._error = f"{cmd[0]} error: {detail}"
                    return
                if not repeat_in_thread:
                    self._playing = False
                    return

    def _stop_locked(self):
        self._gen += 1
        self._playing = False
        proc = self._proc
        self._proc = None
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def stop(self) -> dict:
        with self._lock:
            self._stop_locked()
        return {"ok": True, "speaker": self.status()}

    def toggle(self, track: str | None = None, loop: bool | None = None) -> dict:
        with self._lock:
            playing = self._playing
        if playing:
            return self.stop()
        return self.play(track=track, loop=loop)

    def set_loop(self, enabled: bool) -> dict:
        with self._lock:
            self._loop = bool(enabled)
            was_playing = self._playing
            track = self._track
        if was_playing:
            return self.play(track=track, loop=self._loop)
        return {"ok": True, "speaker": self.status()}

    def set_volume(self, pct: int) -> dict:
        vol = max(0, min(100, int(pct)))
        with self._lock:
            self._volume = vol
        for cmd in (
            ["amixer", "-q", "sset", "Master", f"{vol}%"],
            ["amixer", "-q", "cset", "numid=1", f"{vol}%"],
            ["pactl", "set-sink-volume", "@DEFAULT_SINK@", f"{vol}%"],
        ):
            if shutil.which(cmd[0]):
                try:
                    res = subprocess.run(
                        cmd,
                        stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=1.5,
                    )
                    if res.returncode == 0:
                        break
                except Exception:
                    pass
        return {"ok": True, "speaker": self.status()}

    def status(self) -> dict:
        tracks = self.list_tracks()
        with self._lock:
            track = self._track if self._track in tracks else (tracks[0] if tracks else None)
            return {
                "playing": self._playing,
                "track": track,
                "tracks": tracks,
                "music_dir": "music/",
                "loop": self._loop,
                "volume": self._volume,
                "backend": self._backend,
                "error": self._error,
            }


if __name__ == "__main__":
    spk = Speaker()
    print("Music folder:", spk.music_dir)
    print("Tracks:", spk.list_tracks())
    if len(sys.argv) > 1 and sys.argv[1] == "play":
        res = spk.play(sys.argv[2] if len(sys.argv) > 2 else None, loop=False)
        print(res)
        if res.get("ok"):
            try:
                while spk.status()["playing"]:
                    import time
                    time.sleep(0.25)
            except KeyboardInterrupt:
                spk.stop()
