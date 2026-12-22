import sys
from arm_control import entry
if __name__ == "__main__":
    entry("home" if "--apply" in sys.argv else "home-check")
