"""HTTP helpers for the facility services of the test bed.

The air bearings of the two floating platforms and the overhead camera are
switched on and off through the laboratory's HTTP service. Its address is
specific to the facility, so it is read from the GRASP_LAB_API environment
variable instead of being hard-coded.
"""
import datetime
import os

import requests

LAB_API = os.environ.get("GRASP_LAB_API", "http://lab-api.local").rstrip("/")


def activate(device, state, test_case=""):
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    urls = {
        "reacsa": {
            "on": f"{LAB_API}/reacsa/bearings/on",
            "off": f"{LAB_API}/reacsa/bearings/off",
        },
        "mantis": {
            "on": f"{LAB_API}/mantis/bearings/on",
            "off": f"{LAB_API}/mantis/bearings/off",
        },
        "vicon": {
            "on": f"{LAB_API}/orbitcam/start/tc{test_case}_{timestamp}?subdir=grasp/",
            "off": f"{LAB_API}/orbitcam/stop",
        },
    }

    url = urls[device][state]
    requests.get(url, timeout=3)
    print(f"Opened URL: {url}")
