#!/usr/bin/env python3
"""Sets up a new emulated Wii U without NAND dumps, in one step.

Put the files that this script needs into a folder (default: setup/, see
docs/SETUP_WITHOUT_DUMPS.md) and run, from the repository root:

    py -3 scripts/setup_console.py --console consoles/new       (Windows)
    python3 scripts/setup_console.py --console consoles/new     (Linux)

The console is created in its own folder (--console, default files): the
emulator option --console selects it, so several consoles (and the dumps
of a real one) can live side by side.

The script
  1. creates the console's files: otp.bin and seeprom.bin with new console
     keys (only the keys that are the same on every retail console are
     copied from the donor OTP), and otp_setup.bin, the same OTP with the
     "factory" security level, used for this setup only,
  2. decrypts boot1 from its NUS title (0005001010000100) into the
     BOOT1_SLC.IMG that minute writes to the SLC,
  3. builds the SD card setup_sd.img: minute's boot1 in front of the
     partition, minute, the IOSU fw.img, the stroopwafel plugins and all
     titles in the wafel_install folder of wafel_recovery_setup,
  4. starts the emulator with a blank SLC, SLCCMPT and MLC and drives the
     setup over the debugger port, pressing POWER and EJECT like a person
     at the console: in minute "Backup and Restore" -> "Restore
     BOOT1_SLC.IMG", then "Patch (sd) and boot sdmc:/ios_orig.img"; the
     recovery plugin asks twice whether to format, and MCP then installs
     all titles. The emulator is stopped when MCP reports the update.

After that the console boots on its own:

    ./main --console consoles/new

Options:
    --console <dir>    folder of the new console (default files)
    --input <dir>      folder with the files (default setup)
    --emulator <exe>   emulator binary (default main.exe / ./main)
    --port <n>         debugger port (default 4655)
    --keep-sd          keep setup_sd.img afterwards
    --timeout <min>    give up after this many minutes (default 180)
"""

import argparse
import glob
import hashlib
import os
import re
import socket
import struct
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fat32_image                  # noqa: E402
import make_blank_console as mbc    # noqa: E402
import make_wafel_install as mwi    # noqa: E402

BOOT1_TITLE = "0005001010000100"
OS_TITLE = "000500101000400a"       # IOSU and Cafe OS of OSv10
FONT_TITLE = "0005001b10042400"     # shared fonts (MLC "All")
MENU_TITLES = {"0005001010040000": "JPN", "0005001010040100": "USA",
               "0005001010040200": "EUR"}

OTP_COMMON_KEY = 0xE0
OTP_SECURITY_LEVEL = 0x80
SECURITY_RETAIL = 0x90000000        # bit 31: not "factory" [B: boot0, boot1]

# Files in the console's folder (emulator option --console)
CONSOLE_FILES = ["otp.bin", "otp_setup.bin", "seeprom.bin"]
OVERLAYS = ["slc.bin.overlay", "slccmpt.bin.overlay", "mlc.bin.overlay",
            "seeprom.bin.overlay"]
DUMPS = ["slc.bin", "slccmpt.bin", "mlc.bin"]
SD_IMAGE = "setup_sd.img"
LOG_DIR = "logs/setup"              # in the console's folder (--log-dir)


def fail(msg):
    sys.exit("setup: " + msg)


def say(msg):
    print("[setup] " + msg, flush=True)


# --- inputs -----------------------------------------------------------------

def find_inputs(base):
    """Checks the input folder; returns a dict of the files"""
    need = {
        "donor_otp": os.path.join(base, "otp_donor.bin"),
        "fw_img": os.path.join(base, "fw.img"),
        "minute_boot1": os.path.join(base, "minute", "boot1.img"),
        "minute_fw": os.path.join(base, "minute", "fw.img"),
        "core_ipx": os.path.join(base, "ios_plugins", "00core.ipx"),
        "drsetup_ipx": os.path.join(base, "ios_plugins", "5drsetup.ipx"),
        "boot0": "files/boot0.bin",
        "espresso_key": "files/espresso_key.bin",
    }
    missing = [p for p in need.values() if not os.path.isfile(p)]
    if not os.path.isdir(os.path.join(base, "titles")):
        missing.append(os.path.join(base, "titles") + os.sep)
    if missing:
        fail("missing:\n  " + "\n  ".join(missing))
    if os.path.getsize(need["donor_otp"]) != mbc.OTP_SIZE:
        fail("%s must be 1024 bytes" % need["donor_otp"])
    return need


def read_title(folder):
    """(title id, version, tmd, ticket path) of a NUS title folder"""
    with open(os.path.join(folder, "title.tmd"), "rb") as f:
        tmd = f.read()
    tik = os.path.join(folder, "title.tik")
    if not os.path.isfile(tik):
        tik = os.path.join(folder, "cetk")
    if not os.path.isfile(tik):
        fail("%s: no title.tik (or cetk)" % folder)
    header = mwi.signed_size(struct.unpack_from(">I", tmd, 0)[0])
    version = struct.unpack_from(">H", tmd, header + 0x9C)[0]
    return mwi.title_id(tmd), version, tmd, tik


def find_titles(base):
    titles = {}
    for tmd in glob.glob(os.path.join(base, "titles", "**", "title.tmd"), recursive=True):
        folder = os.path.dirname(tmd)
        tid, version, tmd_data, tik = read_title(folder)
        if tid in titles:
            fail("title %s twice: %s and %s" % (tid, titles[tid]["folder"], folder))
        titles[tid] = {"folder": folder, "version": version, "tmd": tmd_data, "tik": tik}
    if not titles:
        fail("no titles (title.tmd) below %s" % os.path.join(base, "titles"))
    return titles


def check_titles(titles):
    if BOOT1_TITLE not in titles:
        fail("boot1 (title %s) is missing in titles/" % BOOT1_TITLE)
    if OS_TITLE not in titles:
        fail("the OS title %s is missing in titles/" % OS_TITLE)
    menus = [r for t, r in MENU_TITLES.items() if t in titles]
    if len(menus) != 1:
        fail("titles/ must hold exactly one Wii U Menu (%s), found %d"
             % (", ".join(MENU_TITLES), len(menus)))
    if FONT_TITLE not in titles:
        say("warning: %s (shared fonts, MLC \"All\") is missing; "
            "Cafe OS will stop at LoadShared without it" % FONT_TITLE)
    return menus[0]


# --- step 1: console files ------------------------------------------------------

def make_console(console, donor_path):
    donor = open(donor_path, "rb").read()
    rng = mbc.random.SystemRandom()
    otp = mbc.make_otp(donor, rng)      # security level "factory"
    seeprom = mbc.make_seeprom(bytes(otp[0xA0:0xB0]), "eur", rng)
    retail = bytearray(otp)
    level = struct.unpack_from(">I", donor, OTP_SECURITY_LEVEL)[0]
    struct.pack_into(">I", retail, OTP_SECURITY_LEVEL,
                     level if level & 0x80000000 else SECURITY_RETAIL)
    paths = [os.path.join(console, name) for name in CONSOLE_FILES]
    for path, data in zip(paths, (retail, otp, seeprom)):
        with open(path, "wb") as f:
            f.write(data)
    say("console files: " + ", ".join(paths))
    return bytes(otp)


# --- step 2: boot1 from the NUS ------------------------------------------------

def decrypt_boot1(title, common_key):
    """The content of the boot1 title, decrypted with its title key: the
    encrypted ancast image as it is stored in the SLC boot1 area (it is
    identical to the page data of a console's boot1 block)"""
    tmd = title["tmd"]
    tik = open(title["tik"], "rb").read()
    tik_header = mwi.signed_size(struct.unpack_from(">I", tik, 0)[0])
    enc_key = tik[tik_header + 0x7F:tik_header + 0x8F]
    tid = tik[tik_header + 0x9C:tik_header + 0xA4]
    title_key = mbc.aes128_cbc_decrypt(common_key, tid + bytes(8), enc_key)

    header = mwi.signed_size(struct.unpack_from(">I", tmd, 0)[0])
    count = struct.unpack_from(">H", tmd, header + 0x9E)[0]
    if count != 1:
        fail("boot1 title: expected one content, found %d" % count)
    record = mwi.tmd_end(tmd) - 0x30 * count
    cid, index, _, size = struct.unpack_from(">IHHQ", tmd, record)
    sha1 = tmd[record + 0x10:record + 0x24]
    path = os.path.join(title["folder"], "%08x.app" % cid)
    if not os.path.isfile(path):
        path = os.path.join(title["folder"], "%08X.app" % cid)
    data = open(path, "rb").read()
    iv = struct.pack(">H", index) + bytes(14)
    plain = mbc.aes128_cbc_decrypt(title_key, iv, data)[:size]
    if hashlib.sha1(plain).digest() != sha1:
        fail("boot1: the decrypted content does not match its TMD hash "
             "(wrong common key in the donor OTP?)")
    if plain[:4] != b"\xef\xa2\x82\xd9" or len(plain) > 0x20000:
        fail("boot1: not an ancast image of at most 0x20000 bytes")
    say("boot1 v%d decrypted, SHA-1 %s" % (title["version"], sha1.hex()))
    return plain.ljust(0x20000, b"\0")


# --- step 3: SD card -----------------------------------------------------------

def install_entries(titles):
    """sd:/wafel_install/<tid>/... for every title except boot1"""
    entries = {}
    for tid, t in sorted(titles.items()):
        if tid == BOOT1_TITLE:
            continue
        certs = mwi.cert_chain(t["tmd"], mwi.tmd_end(t["tmd"]))
        tik = open(t["tik"], "rb").read()
        certs.update(mwi.find_chain(tik, mwi.signed_size(struct.unpack_from(">I", tik, 0)[0])))
        missing = [n for n in ("CA00000003", "CP0000000b", "XS0000000c") if n not in certs]
        if missing:
            fail("%s: certificates missing: %s" % (t["folder"], ", ".join(missing)))
        dest = "wafel_install/%s/" % tid
        entries[dest + "title.tmd"] = os.path.join(t["folder"], "title.tmd")
        entries[dest + "title.tik"] = t["tik"]
        entries[dest + "title.cert"] = certs["CA00000003"] + certs["CP0000000b"] + certs["XS0000000c"]
        for name in os.listdir(t["folder"]):
            if name.lower().endswith((".app", ".h3")):
                entries[dest + name.lower()] = os.path.join(t["folder"], name)
    return entries


def make_sd(path, inputs, titles, boot1_img):
    entries = {
        "minute.img": inputs["minute_fw"],
        "ios_orig.img": inputs["fw_img"],
        "wiiu/ios_plugins/00core.ipx": inputs["core_ipx"],
        "wiiu/ios_plugins/5drsetup.ipx": inputs["drsetup_ipx"],
        "BOOT1_SLC.IMG": boot1_img,
    }
    entries.update(install_entries(titles))
    size = fat32_image.write_image(path, entries, boot1=inputs["minute_boot1"])
    say("SD card: %s (%d MiB, %d titles to install)" % (path, size, len(titles) - 1))


# --- step 4: the setup boot ----------------------------------------------------

class Emulator:
    """The emulator process, its console output and its debugger port"""

    SELECTED = re.compile(r"Debug serial: > (.*) <$")

    def __init__(self, exe, args, port, log_dir):
        self.log_dir = log_dir
        os.makedirs(log_dir, exist_ok=True)
        self.log = open(os.path.join(log_dir, "emulator.txt"), "w", encoding="utf-8",
                        errors="replace", buffering=1)
        self.lock = threading.Lock()
        self.serial = []          # minute's serial lines
        self.selected = None      # selected menu item
        self.menus = 0            # menu redraws seen
        self.mark = 0             # menu redraws before the last press
        self.last_serial = 0.0    # when the last serial line came
        self.proc = subprocess.Popen([exe] + args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL)
        threading.Thread(target=self._read, daemon=True).start()
        self.sock = None
        deadline = time.time() + 60
        while self.sock is None:
            try:
                self.sock = socket.create_connection(("127.0.0.1", port), timeout=600)
            except OSError:
                if time.time() > deadline or self.proc.poll() is not None:
                    self.stop()
                    fail("cannot connect to the emulator's debugger port %d" % port)
                time.sleep(0.5)
        self.dbg = self.sock.makefile("rwb")
        self.dbg.readline()  # greeting

    def _read(self):
        try:
            self._read_lines()
        except Exception:
            import traceback
            with open(os.path.join(self.log_dir, "reader_error.txt"), "w") as f:
                traceback.print_exc(file=f)
            raise

    def _read_lines(self):
        for raw in self.proc.stdout:
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            self.log.write(line + "\n")
            if "Debug serial: " not in line:
                continue
            with self.lock:
                self.serial.append(line.split("Debug serial: ", 1)[1])
                self.last_serial = time.time()
                m = self.SELECTED.search(line)
                if m:
                    self.selected = m.group(1).strip()
                if "[POWER] Next  [EJECT] Select" in line:
                    self.menus += 1
        self.log.flush()

    def command(self, cmd):
        self.dbg.write((cmd + "\n").encode())
        self.dbg.flush()
        while True:
            line = self.dbg.readline()
            if not line:
                fail("the emulator closed the debugger connection")
            if line.startswith(b"@@@ done"):
                return

    def press(self, button):
        with self.lock:
            self.mark = self.menus
        self.command("pause")
        self.command("button " + button)
        self.command("run")

    def alive(self):
        return self.proc.poll() is None

    def wait_serial(self, text, start, timeout=120):
        """Waits for a serial line that contains text; returns its index"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self.lock:
                for i in range(start, len(self.serial)):
                    if text in self.serial[i]:
                        return i
            if not self.alive():
                fail("the emulator stopped (see %s/emulator.txt)" % self.log_dir)
            time.sleep(0.2)
        fail("minute did not show \"%s\" (see %s/emulator.txt)" % (text, self.log_dir))

    def wait_menu(self, count, timeout=60):
        """Waits for a redraw of the menu after count redraws and until
        minute is quiet for two seconds: it draws its first menu twice"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self.lock:
                if self.menus > count and time.time() - self.last_serial > 2.0:
                    return self.menus, self.selected
            if not self.alive():
                fail("the emulator stopped (see %s/emulator.txt)" % self.log_dir)
            time.sleep(0.2)
        fail("minute's menu did not appear (see %s/emulator.txt)" % self.log_dir)

    def choose(self, item):
        """Moves to a menu item with POWER and selects it with EJECT"""
        _, selected = self.wait_menu(self.mark)
        for _ in range(64):
            if selected == item:
                self.press("eject")
                return
            self.press("power")
            _, selected = self.wait_menu(self.mark)
        fail("minute has no menu item \"%s\"" % item)

    def stop(self):
        if self.sock:
            try:
                self.sock.settimeout(10)
                self.command("pause")
                self.command("quit")
            except BaseException:
                pass  # the emulator closes the connection when it quits
        try:
            self.proc.wait(30)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.log.close()


class Syslog:
    """Follows syslog.txt (IOSU's syslog, written by the emulator)"""

    def __init__(self, path):
        self.path = path
        self.pos = 0
        self.text = ""

    def poll(self):
        if os.path.isfile(self.path):
            with open(self.path, "rb") as f:
                f.seek(self.pos)
                data = f.read()
            self.pos += len(data)
            self.text += data.decode("utf-8", "replace")
        return self.text


def run_setup(exe, console, port, timeout):
    log_dir = os.path.join(console, LOG_DIR)
    args = ["--autorun", "--console", console, "--log-dir", log_dir,
            "--blank-storage", "--rtc-power-loss",
            "--otp", os.path.join(console, "otp_setup.bin"),
            "--sd", os.path.join(console, SD_IMAGE), "--debug-port", str(port)]
    say("starting the emulator: %s %s" % (exe, " ".join(args)))
    emu = Emulator(exe, args, port, log_dir)
    try:
        # minute: write boot1 to the SLC
        emu.wait_serial("Showing menu", 0, timeout=300)
        say("minute: Backup and Restore -> Restore BOOT1_SLC.IMG")
        emu.choose("Backup and Restore")
        start = len(emu.serial)
        emu.choose("Restore BOOT1_SLC.IMG")
        emu.wait_serial("[EJECT/P] Yes", start)
        emu.press("eject")
        i = emu.wait_serial("pages failed to program", start, timeout=300)
        if not emu.serial[i].startswith("0 pages"):
            fail("minute: " + emu.serial[i])
        emu.wait_serial("Press POWER/Q to exit", start)
        emu.press("power")

        # minute: boot the retail IOSU with the plugins
        say("minute: Patch (sd) and boot sdmc:/ios_orig.img")
        emu.choose("Return to Main Menu")
        emu.choose("Patch (sd) and boot sdmc:/ios_orig.img")

        # wafel_recovery_setup asks twice whether to format (MLC, then
        # SLCCMPT) and drops presses that came before its question, so
        # EJECT is pressed until MCP goes on.
        syslog = Syslog(os.path.join(log_dir, "syslog.txt"))
        deadline = time.time() + timeout * 60
        for marker, what in (("MCP: Formatting Device mlc", "format MLC"),
                             ("MCP: Update 1st stage", "format SLCCMPT, install")):
            say("recovery: answering \"%s\" with EJECT" % what)
            while marker not in syslog.poll():
                if time.time() > deadline or not emu.alive():
                    fail("the recovery did not go on (see %s/)" % log_dir)
                emu.press("eject")
                time.sleep(5)

        say("MCP is installing the titles, this takes a while")
        last = time.time()
        while "System update was successful" not in syslog.poll():
            if time.time() > deadline or not emu.alive():
                fail("the install did not finish (see %s/syslog.txt)" % log_dir)
            if time.time() - last > 60:
                say("still installing (%d syslog lines)" % syslog.text.count("\n"))
                last = time.time()
            time.sleep(2)
        while "PM_OFF" not in syslog.poll() and time.time() < deadline and emu.alive():
            time.sleep(1)
        say("MCP: System update was successful")
    finally:
        emu.stop()


# ---------------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--console", default="files")
    ap.add_argument("--input", default="setup")
    ap.add_argument("--emulator", default="main.exe" if os.name == "nt" else "./main")
    ap.add_argument("--port", type=int, default=4655)
    ap.add_argument("--keep-sd", action="store_true")
    ap.add_argument("--timeout", type=int, default=180)
    args = ap.parse_args()

    os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    if not os.path.isfile(args.emulator):
        fail("emulator %s not found; build it first" % args.emulator)
    console = args.console
    sd_image = os.path.join(console, SD_IMAGE)
    existing = [p for p in [os.path.join(console, name) for name in
                            CONSOLE_FILES + OVERLAYS + DUMPS]
                + [sd_image, sd_image + ".overlay"] if os.path.exists(p)]
    if existing:
        fail("these files exist already; move them away or choose another "
             "--console to set up a new console:\n  " + "\n  ".join(existing))

    inputs = find_inputs(args.input)
    titles = find_titles(args.input)
    region = check_titles(titles)
    say("%d titles, Wii U Menu %s" % (len(titles), region))

    os.makedirs(console, exist_ok=True)
    otp = make_console(console, inputs["donor_otp"])
    boot1 = decrypt_boot1(titles[BOOT1_TITLE], otp[OTP_COMMON_KEY:OTP_COMMON_KEY + 16])
    make_sd(sd_image, inputs, titles, boot1)
    run_setup(os.path.abspath(args.emulator), console, args.port, args.timeout)

    if not args.keep_sd:
        for path in (sd_image, sd_image + ".overlay"):
            if os.path.exists(path):
                os.remove(path)
    say("done. Start the console with:  %s --console %s" % (args.emulator, console))
    say("%s is only needed for this setup; keep a copy of %s to go back to "
        "the freshly installed console"
        % (os.path.join(console, "otp_setup.bin"), os.path.join(console, "*.overlay")))


if __name__ == "__main__":
    main()
