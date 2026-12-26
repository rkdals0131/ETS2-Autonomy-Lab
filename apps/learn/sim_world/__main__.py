"""기록된 프레임 시간과 GPU 사용량을 비교한다."""
import argparse
import sys

from . import budget


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    budget.add_parser(parser.add_subparsers(dest="cmd", required=True))
    return budget.report_main(parser.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
