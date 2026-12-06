#!/usr/bin/env python3

import json
import traceback
import rclpy
from rclpy.node import Node
import subprocess
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import NavSatFix, NavSatStatus
import sys
import os
import time
import requests
import stat

from .wifi_scanner import WifiScanner

status = "nmcli radio wifi"
enable = "nmcli radio wifi on"
iist = "nmcli dev wifi list"

DEVNULL = open(os.devnull, 'w')

class WifiGeolocationNode(Node):
    def __init__(self, node_name = "wifi_geolocation_node"):
        super().__init__(node_name = node_name)
        self.log = self.get_logger()
        self.clock = self.get_clock()
        self.scanner = WifiScanner(log_error = self.log.error)

        # Mozilla Location Service was shut down in 2024; use google or unwiredlabs with a real key.
        # This is a rough (tens of metres) position for display/initial guesses only, never for driving.
        self.declare_parameter('provider', 'google')
        self.declare_parameter('api_key', '')
        self.declare_parameter('frame_id', 'base_footprint')
        self.declare_parameter('interval', 20.0)
        self.declare_parameter('consider_ip', False)

        self.provider = self.get_parameter('provider')._value
        self.api_key = self.get_parameter('api_key')._value
        self.consider_ip = self.get_parameter('consider_ip')._value

        self.frame_id = self.get_parameter('frame_id')._value
        if not self.api_key:
            self.log.fatal("api_key parameter is empty; set it for provider '%s'" % self.provider)
            raise SystemExit(1)
        if self.provider == "google":
            self.url = 'https://www.googleapis.com/geolocation/v1/geolocate?key=%s' % self.api_key
        elif self.provider == "unwiredlabs":
            self.url = 'https://us1.unwiredlabs.com/v2/process.php'
        else:
            self.log.fatal("invalid provider %s (use google or unwiredlabs)" % self.provider)
            raise SystemExit(1)

        self.pub_fix = self.create_publisher(NavSatFix, "fix", 10)
        self.timer = self.create_timer(self.get_parameter('interval')._value, self.on_timer)

        self.errors_scan = 0
        self.errors_geolocation = 0

    def on_timer(self):
        scan_data = self.scanner.scan()
        if not scan_data:
            self.errors_scan += 1
            if self.errors_scan > 0:
                self.log.warn("could not scan after %d tries" % self.errors_scan)
            return
        self.errors_scan = 0

        result = self.geolocate(scan_data)
        if result is None:
            self.errors_geolocation += 1
            if self.errors_geolocation > 5:
                self.log.warn("could not geolocate after %d tries" % self.errors_geolocation)
            return

        self.errors_geolocation = 0

        loc = result.get("location") or {}
        if "lat" not in loc or "lng" not in loc:
            self.log.warn("geolocation response has no location: %s" % result)
            return
        msg = NavSatFix()
        msg.header.stamp = self.clock.now().to_msg()
        msg.header.frame_id = self.frame_id
        # Not a satellite fix: report NO_FIX so consumers never treat this as GNSS.
        # (The default status value 0 means STATUS_FIX.)
        msg.status.status = NavSatStatus.STATUS_NO_FIX
        msg.status.service = 0
        msg.latitude = float(loc["lat"])
        msg.longitude = float(loc["lng"])
        msg.altitude = float('nan')
        accuracy = float(result.get("accuracy", 1000.0))   # metres, 1-sigma-ish radius
        var = accuracy ** 2
        msg.position_covariance = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, 1e6]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.pub_fix.publish(msg)

    def geolocate(self, scan_data):
        if self.provider == "unwiredlabs":
            wifi_list = []
            for ap in scan_data:
                quality = 100 - ap.get("signalLevel", 50)
                dbm = int((quality / 2) - 100)
                wifi_list.append({
                    "bssid": ap["macAddress"],
                    "signal": dbm
                })
            data = {
                "token": self.api_key,
                "wifi": wifi_list,
                "address": 0
            }
        else:
            data = {
                "radioType": "gsm",
                "considerIp": self.consider_ip,
                "wifiAccessPoints": scan_data,
            }

        try:
            r = requests.post(self.url, json = data, timeout = 3, headers = {
                "User-Agent": "Mozilla/5.0 (X11; Ubuntu; Linux x86_64; rv:89.0) Gecko/20100101 Firefox/89.0",
            })
            if r.status_code != 200:
                self.log.error("API returned status code %d: %s" % (r.status_code, r.text))
                return None
            res = json.loads(r.content.decode("utf-8"))
            if self.provider == "unwiredlabs":
                if res.get("status") == "ok":
                    return {
                        "location": {
                            "lat": res.get("lat", 0.0),
                            "lng": res.get("lon", 0.0)
                        },
                        "accuracy": res.get("accuracy", 0.0)
                    }
                else:
                    self.log.error("Unwired Labs error: %s" % res.get("message", "unknown"))
                    return None
            return res
        except requests.exceptions.RequestException:
            self.log.warn("Request exception: %s" % traceback.format_exc())
            return None
        except ValueError:
            self.log.error("Failed to parse JSON response")
            return None
        
def main(args=None):
    rclpy.init(args=args)
    node = WifiGeolocationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
