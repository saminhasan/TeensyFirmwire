import multiprocessing as mp
import sys
import os
import logging

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot import run as robot_run
from ui import App


def main():
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s", force=True)
    logging.getLogger("hexlink.rx").setLevel(logging.DEBUG)

    parent_conn, child_conn = mp.Pipe()

    robot_proc = mp.Process(target=robot_run, args=(child_conn,))
    robot_proc.start()
    child_conn.close()

    try:
        app = App(pipe=parent_conn)
        app.run()
    finally:
        try:
            parent_conn.close()
        except OSError:
            pass

        robot_proc.join(timeout=2.0)

        if robot_proc.is_alive():
            logging.getLogger(__name__).warning("robot process did not exit cleanly; terminating")
            robot_proc.terminate()
            robot_proc.join(timeout=2.0)


if __name__ == "__main__":
    mp.freeze_support()
    main()
