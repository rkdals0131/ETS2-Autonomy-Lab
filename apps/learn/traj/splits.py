"""학습과 개발용 도로 목록 및 녹화 분기에서 공용으로 쓰는 경계 검사."""
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
LEARN = REPO/"apps/learn"
TRAIN = """s42-de-city-2500 s42-de-start s42-drive2-exit s42-drive3-city s42-drive4-rb s42-drive4-road1
s42-drive4-road2 s42-drive4-road3 s42-drive4-town s42-drive5-city s42-sd-koln s47-sd-origin
s51-han-10R s51-han-12S s51-mon-01L s51-mon-02R s56-berlin s56-bordeaux
s56-bremen s56-lille s57-hannover s57-montpellier s68-dresden s68-frankfurt""".split()
DEV = "s42-sd-dijon s47-sd-calais s56-erfurt s57-munchen s63-kassel".split()
LOCKED = ("s56-lyon", "s57-reims", "s63-stuttgart", "s68-hamburg", "s68-leipzig", "game-13")


def reject_locked(*paths):
    for value in paths:
        if any(name in str(value).lower() for name in LOCKED):
            raise ValueError(f"Locked strip in development input: {value}")


def check_split(role, strip, *paths):
    reject_locked(strip, *paths)
    if strip not in (TRAIN if role == "train" else DEV):
        raise ValueError(f"{strip} outside {role}")


def checked(role, row):
    args = row["args"]
    check_split(role, row["strip"], row["name"], *args, row.get("model"))
    if Path(row["name"]).name != row["name"] or args[args.index("--map-name") + 1] != row["strip"]:
        raise ValueError(row["name"])
    return row
