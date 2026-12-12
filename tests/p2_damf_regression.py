"""Compare PCM from a native 5.1.4 P2 test clip in WAV and DAMF."""

import argparse
from pathlib import Path
import struct
import subprocess
import tempfile


def decode(executable, source, output, *options):
    result = subprocess.run(
        [executable, "-i", source, "-o", output, "--duration", "1s", *options],
        capture_output=True,
    )
    if result.returncode:
        raise RuntimeError(result.stderr.decode(errors="replace"))


def wave_pcm(data):
    offset = 12
    while offset + 8 <= len(data):
        tag, size = struct.unpack_from("<4sI", data, offset)
        if tag == b"data":
            return data[offset + 8:offset + 8 + size]
        offset += 8 + size + size % 2
    raise ValueError("WAV data chunk missing")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("source", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as work:
        wav = Path(work) / "reference.wav"
        manifest = Path(work) / "export.atmos"
        decode(args.executable.resolve(), args.source, wav, "--layout", "5.1.4")
        decode(args.executable.resolve(), args.source, manifest, "--output-format", "damf")
        caf = manifest.with_suffix(".atmos.audio").read_bytes()
        assert caf[:4] == b"caff"
        assert struct.unpack_from(">d4sIIIII", caf, 20) == (48000, b"lpcm", 2, 30, 1, 10, 24)
        assert len(caf) == 68 + 48000 * 30
        assert caf[68:] == wave_pcm(wav.read_bytes())
        metadata = manifest.with_suffix(".atmos.metadata").read_text()
        for x, y in ((-1, 1), (1, 1), (-1, -1), (1, -1)):
            assert f"pos: [{x}, {y}, 1]" in metadata
        print("P2 DAMF and native 5.1.4 WAV match exactly")


if __name__ == "__main__":
    main()
