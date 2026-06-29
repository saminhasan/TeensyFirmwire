import multiprocessing as mp
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot import run as robot_run
from ui import App


def main():
    parent_conn, child_conn = mp.Pipe()

    robot_proc = mp.Process(target=robot_run, args=(child_conn,), daemon=True)
    robot_proc.start()
    child_conn.close()

    app = App(pipe=parent_conn)
    app.run()

    parent_conn.close()
    robot_proc.join()


if __name__ == "__main__":
    mp.freeze_support()
    main()
