"""Assemble a .pfasm file or a named example into a raw little-endian image."""
import argparse
from pathlib import Path
from hashlib import sha256

if __package__:
    from .pfasm import assemble
else:
    from pfasm import assemble


def main():
    examples = {path.stem: path for path in (Path(__file__).resolve().parents[1] / "examples").glob("*.pfasm")}
    parser = argparse.ArgumentParser(description=__doc__)
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument("--example", choices=sorted(examples))
    src.add_argument("--source", type=Path, help="user assembly file")
    parser.add_argument("-o", "--output", required=True, type=Path)
    parser.add_argument("--clock-mhz", type=int, default=40,
                        help="integer MHz for DELAY_US only (default 40). DELAY counts raw clocks")
    parser.add_argument("--listing", action="store_true", help="print word addresses and hex words")
    args = parser.parse_args()
    source = examples[args.example] if args.example else args.source
    if source.resolve() == args.output.resolve():
        parser.error("choose an output path distinct from the input")
    text = source.read_text(encoding="utf-8")
    try:
        words = assemble(text, clock_mhz=args.clock_mhz)
    except ValueError as error:
        parser.error(str(error))
    data = b"".join(w.to_bytes(2, "little") for w in words)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(data)
    if args.listing:
        for pc, word in enumerate(words):
            print(f"{pc:02X}  {word:04X}")
    print(f"{args.output}  {len(words)}/128 words, {len(data)} bytes  SHA-256 {sha256(data).hexdigest()}")


if __name__ == "__main__":
    main()
