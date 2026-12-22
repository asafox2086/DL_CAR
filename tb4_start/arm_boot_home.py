import sys
from arm_control import entry
if __name__ == "__main__":
    entry("home-check" if "check" in sys.argv else "boot" if "boot" in sys.argv else "home")
