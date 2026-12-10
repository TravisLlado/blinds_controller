# PlatformIO extra script for the controllers' uploads.
#
# Adds two tasks under each controller env's "Custom" folder in the
# PlatformIO sidebar:
#   Upload OTA  -- WiFi (espota) to the env's upload_port (<room>blinds.local)
#   Upload USB  -- USB (esptool), serial port auto-detected
#
# From the command line:
#   pio run -e bedroom_controller -t upload_ota       (same as plain -t upload)
#   pio run -e bedroom_controller -t upload_usb
#   pio run -e bedroom_controller -t upload --upload-port /dev/cu.usbmodem...
#
# WiFi uploads get OTA_PASSWORD from credentials.h -- the same file the
# firmware reads it from -- so the password lives in one place.
import os
import re

Import("env")  # noqa: F821 -- provided by PlatformIO

USB_ENV_VAR = "BLINDS_UPLOAD_USB"

usb = (os.environ.get(USB_ENV_VAR) == "1" or
       env.subst("$UPLOAD_PORT").startswith("/dev/"))  # noqa: F821

if usb:
    env.Replace(UPLOAD_PROTOCOL="esptool")  # noqa: F821
    if not env.subst("$UPLOAD_PORT").startswith("/dev/"):  # noqa: F821
        env.Replace(UPLOAD_PORT="")  # noqa: F821 -- let PlatformIO auto-detect
else:
    def add_ota_password(source, target, env):
        path = os.path.join(os.environ.get("CREDENTIALS_INCLUDE", ""), "credentials.h")
        try:
            with open(path) as f:
                match = re.search(r'OTA_PASSWORD\s*(?:=|\{)\s*"([^"]*)"', f.read())
        except OSError:
            match = None
        if not match:
            raise SystemExit("ota_upload.py: OTA_PASSWORD not found in " + path)
        env.Append(UPLOADERFLAGS=["--auth=" + match.group(1)])

    env.AddPreAction("upload", add_ota_password)  # noqa: F821

# The custom tasks run a normal upload of this env in a child pio process;
# Upload USB sets USB_ENV_VAR so the child takes the USB branch above.
_pio = '"$PYTHONEXE" -m platformio run -d "$PROJECT_DIR" -e $PIOENV -t upload'

env.AddCustomTarget(  # noqa: F821
    name="upload_ota",
    dependencies=None,
    actions=[_pio],
    title="Upload OTA",
    description="Build and upload over WiFi to " + env.GetProjectOption("upload_port", "upload_port"),  # noqa: F821
)
env.AddCustomTarget(  # noqa: F821
    name="upload_usb",
    dependencies=None,
    actions=[USB_ENV_VAR + "=1 " + _pio],
    title="Upload USB",
    description="Build and upload over USB (port auto-detected)",
)
