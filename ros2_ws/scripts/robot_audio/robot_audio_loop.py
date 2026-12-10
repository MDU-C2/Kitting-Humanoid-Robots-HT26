"""Play a 16 kHz mono 16-bit WAV on the G1 speaker through the robot's voice service.

    python robot_audio_loop.py <interface> <file.wav> [volume 0-100] [once]

Loops until SIGINT/SIGTERM (stop.sh), or plays once with 'once'. Then PlayStop and the
volume back to what it was before.
"""
import signal, sys, time, wave
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

iface, path = sys.argv[1], sys.argv[2]
vol = int(sys.argv[3]) if len(sys.argv) > 3 else 100
once = len(sys.argv) > 4 and sys.argv[4] == "once"
w = wave.open(path)
if (w.getframerate(), w.getnchannels(), w.getsampwidth()) != (16000, 1, 2):
    sys.exit(f"{path}: {w.getframerate()} Hz, {w.getnchannels()} ch, {8 * w.getsampwidth()} bit; "
             "need 16000 Hz, mono, 16 bit (ffmpeg -i in.wav -ar 16000 -ac 1 -sample_fmt s16 out.wav)")
pcm = w.readframes(w.getnframes())
BPS = 32000                       # bytes per second
CHUNK = 96000                     # 3 s per call, as the SDK example
LEAD = 2.0                        # send this far ahead of playback

ChannelFactoryInitialize(0, iface)
c = AudioClient(); c.SetTimeout(10.0); c.Init()
code, old = c.GetVolume()
print(f"GetVolume -> code {code}, {old}", flush=True)
old_vol = old.get("volume") if isinstance(old, dict) else None
print(f"SetVolume({vol}) -> {c.SetVolume(vol)}", flush=True)

stop = False
def _stop(*_):
    global stop; stop = True
signal.signal(signal.SIGINT, _stop); signal.signal(signal.SIGTERM, _stop)

APP = "karis_audio"
sid = str(int(time.time() * 1000))
t0 = time.time(); sent = 0.0; loops = 0
try:
    while not stop:
        for off in range(0, len(pcm), CHUNK):
            chunk = pcm[off:off + CHUNK]
            while not stop and time.time() < t0 + sent - LEAD:
                time.sleep(0.05)
            if stop:
                break
            ret = c.PlayStream(APP, sid, chunk)
            code = ret[0] if isinstance(ret, tuple) else ret
            if code != 0:
                print(f"PlayStream code {code}", flush=True)
            sent += len(chunk) / BPS
        else:
            loops += 1
            print(f"loop {loops} sent ({sent:.1f} s audio)", flush=True)
            if once:
                while not stop and time.time() < t0 + sent + 0.5:   # let it finish playing
                    time.sleep(0.05)
                break
finally:
    c.PlayStop(APP)
    print("PlayStop sent", flush=True)
    if old_vol is not None:
        print(f"SetVolume({old_vol}) restore -> {c.SetVolume(int(old_vol))}", flush=True)
    else:
        print("old volume unknown: not restored", flush=True)
