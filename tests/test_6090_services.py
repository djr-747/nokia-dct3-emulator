"""NME-3 5.13 A local network operations. Run under tools/safe_run.sh."""
import argparse
from concurrent.futures import ThreadPoolExecutor

from keypad_6090 import C54, HLE, Replay, press


FORWARD = "6558b076910ce6c8b1bf51bc9578ab0e90931850902a950a049b6a82d85e4d78"
INACTIVE = "7660b3eac5b192748443e6dcf6532e44ab29ca7ab5d7a2f7a515efd698dbecb9"
WAITING = "6892ba422d3700fa93f39000ee5b0d1c47ba3d973f6a9896c84f204fb7dec649"


def divert(menu, backend):
    keys = (press(f"menu 5 {menu} 1", 267_000_000)
            + press("down menu 5 4 3 2 1 menu", 330_000_000)
            + press("c c c c", 478_000_000)
            + press(f"menu 5 {menu} 3", 582_000_000)
            + press("menu c c c c c", 721_000_000)
            + press(f"menu 5 {menu} 2", 844_000_000)
            + press("c c", 967_000_000))
    run = Replay(f"divert-{menu}", backend, 364_000_000, keys, live=True)
    for i in (12, 20):
        run.screen(i, FORWARD)
    run.screen(21, "c1be46c58828c4d8eedb016df27153ee578388b0e5155cc4ebffd438346d9c39")  # 54321
    run.screen(30, INACTIVE)


def all_groups():
    keys = (press("* 2 1 * 1 2 3 4 5 # menu", 267_000_000)
            + press("menu c c c", 478_000_000)
            + press("* # 2 1 # menu", 564_000_000)
            + press("menu c down down c", 742_000_000)
            + press("menu 5 5", 848_000_000)
            + press("c", 974_000_000))
    run = Replay("erase-diverts", HLE, 363_000_000, keys, live=True)
    for i in (11, 21):
        run.screen(i, FORWARD)
        run.screen(i + 1, "37f35ffd8baba96fe5470495d48da71f2de2bc973b69d11b2b810946358d1a86")  # 12345
    run.screen(24, "950589e38edb257d679817eabf73bb44ed8d68caaa23146b1325287322cc1eae")  # Fax
    run.screen(25, "4a4f09b79ca7a3fe0e9f1d2228e865c7b69b37747f26713d12ec73b6383e6bf7")  # Data
    run.screen(29, INACTIVE)


def waiting():
    keys = (press("menu 4 1 4 1", 267_000_000)
            + press("c c c c", 420_000_000)
            + press("menu 4 1 4 3", 555_000_000)
            + press("c c c c c", 687_000_000)
            + press("menu 4 1 4 2", 823_000_000)
            + press("c c c c", 954_000_000))
    run = Replay("waiting", HLE, 367_000_000, keys, live=True)
    run.screen(5, WAITING)
    run.screen(14, WAITING)
    run.screen(24, INACTIVE)


def subscriber():
    # Enable on the handset SIM, query from the radio SIM, then switch back.
    keys = (press("* 4 3 # menu", 267_000_000) + press("c c", 404_000_000)
            + press("menu 4 2 7 1", 508_000_000)
            + press("menu 4 1 4 3", 640_000_000)
            + press("c c c c", 738_000_000)
            + press("menu 4 2 7 2", 840_000_000)
            + press("* # 4 3 # menu", 951_000_000)
            + press("down down c", 1_090_000_000))
    run = Replay("ss-readers", HLE, 640_000_000, keys, live=True, handset=True,
                 reader_restart=True, options=("HS_SIM_PROFILE=optus",))
    run.require("[rte2hj-cell] reader=handset home=05F520 cell=05F520")
    # First interrogation after a reader restart. ReturnResult for
    # interrogateSS, status 04 (provisioned, inactive) on the radio SIM.
    run.require("2A1C0DA20B020101300602010E800104")
    run.screen(5, WAITING)
    run.screen(32, WAITING)
    run.screen(33, "6448a1c68983d4dc9e920f5d38758abadc2a660dfe3795ece3aaee45f61dec82")
    run.screen(34, "1301816ee077fbd865aab4fa7fe91487b3103c27cd36d8d47b1fa28eeb2450f6")


CASES = {"always": lambda: divert(1, C54), "busy": lambda: divert(2, HLE),
         "unreachable": lambda: divert(4, HLE), "erase": all_groups,
         "waiting": waiting, "readers": subscriber}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=list(CASES))
    case = parser.parse_args().case
    names = [case] if case else list(CASES)
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs = [pool.submit(CASES[name]) for name in names]
        for job in jobs:
            job.result()
    print("6090 local supplementary service checks passed.")
