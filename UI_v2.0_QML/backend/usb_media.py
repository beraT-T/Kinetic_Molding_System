"""
USB bellekten STL ice aktarma (v2.3) - saf Python (Qt'siz), birim test edilir.

NEDEN: Raspberry Pi OS Lite'ta masaustu yok -> USB bellek OTOMATIK BAGLANMAZ; dosya
secici bellegi hic gormez (sahada gozlendi, 2026-11-27).
COZUM: udisks2 (Pi'de kurulu olmali: sudo apt install udisks2). Kiosk tty1'de AKTIF
oturumda calistigi icin polkit, root parolasi olmadan 'udisksctl mount'a izin verir.
(SSH oturumundan calistirilirsa "Not authorized" doner - beklenen.)

Akis: listele (lsblk JSON) -> SALT OKUNUR bagla (udisksctl mount -o ro) -> .stl tara
-> (ProjectStore kopyalar) -> cikar (udisksctl unmount).
Bellek uzerinde hicbir dosya DEGISTIRILMEZ (salt okunur).

Komutlar enjekte edilebilir runner ile calisir: runner(argv, timeout_s) -> (rc, out, err).
"""
import json
import os
import re
import shutil
import subprocess

# Sistem diski ASLA USB sayilmaz (v2.3 panel bulgusu: Pi'nin SD karti lsblk'da HOTPLUG=1
# gorunuyor; "hotplug = USB" varsayimi SD kartin kokunu (/) taratti ve ~/stl ile repo
# icindeki STL'leri "USB'de" gibi listeledi). Kural: yalniz TRAN=usb olan disk; sistem
# baglama noktasi tasiyan disk tumden dislanir; mevcut baglama yalniz /media, /run/media,
# /mnt altindaysa kullanilir.
SYSTEM_MOUNTS = ("/", "/boot", "/boot/firmware", "/usr", "/var", "/home", "/etc", "[SWAP]")
NON_USB_PREFIXES = ("mmcblk", "nvme", "zram", "loop", "ram")
REMOVABLE_MOUNT_ROOTS = ("/media/", "/run/media/", "/mnt/")

SKIP_DIRS = {"System Volume Information", "$RECYCLE.BIN", ".Trashes", ".Spotlight-V100",
             ".fseventsd", ".TemporaryItems", "lost+found"}
MAX_DEPTH = 4
MAX_FILES = 500
CMD_TIMEOUT_S = 20


def default_runner(argv, timeout_s=CMD_TIMEOUT_S):
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=timeout_s)
        return p.returncode, p.stdout, p.stderr
    except FileNotFoundError:
        return 127, "", f"{argv[0]}: bulunamadı"
    except subprocess.TimeoutExpired:
        return 124, "", f"{argv[0]}: zaman aşımı"


class UsbError(Exception):
    """Operatore gosterilecek metinle hata."""


class UsbMedia:
    def __init__(self, runner=None, which=None, mount_roots=REMOVABLE_MOUNT_ROOTS):
        self._run = runner or default_runner
        self._which = which or shutil.which
        self._roots = tuple(mount_roots)      # testte gecici klasor
        self.mounted_by_us = {}           # dev -> mountpoint (cikarirken yalniz bunlar)

    def unavailable_reason(self):
        missing = [c for c in ("lsblk", "udisksctl") if not self._which(c)]
        if missing:
            return ("Bu sistemde USB içe aktarma kullanılamıyor (" + ", ".join(missing) +
                    " yok). Raspberry Pi'de: sudo apt install udisks2")
        return ""

    # ---------------- aygitlar ----------------
    def list_devices(self):
        """USB'ye bagli, dosya sistemi olan bolumler:
        [{dev, label, fstype, size, mountpoint}]"""
        rc, out, err = self._run(["lsblk", "-J", "-b", "-o",
                                  "NAME,PATH,LABEL,FSTYPE,SIZE,MOUNTPOINT,RM,HOTPLUG,TRAN,TYPE"])
        if rc != 0:
            raise UsbError(f"Aygıt listesi alınamadı: {(err or '').strip() or rc}")
        try:
            data = json.loads(out)
        except ValueError:
            raise UsbError("Aygıt listesi okunamadı.")
        found = []

        def mounts(node):
            out = [node.get("mountpoint") or ""]
            for ch in node.get("children") or []:
                out += mounts(ch)
            return out

        def walk(node):
            if node.get("fstype") and node.get("type") in ("part", "disk"):
                fs = str(node.get("fstype"))
                if fs not in ("swap", "LVM2_member", "crypto_LUKS"):
                    found.append({"dev": node.get("path") or ("/dev/" + node.get("name", "")),
                                  "label": node.get("label") or "",
                                  "fstype": fs,
                                  "size": int(node.get("size") or 0),
                                  "mountpoint": node.get("mountpoint") or ""})
            for ch in node.get("children") or []:
                walk(ch)
        for n in data.get("blockdevices") or []:
            name = str(n.get("name") or "")
            if n.get("tran") != "usb" or name.startswith(NON_USB_PREFIXES):
                continue                     # yalniz USB disk (hotplug/rm YETMEZ)
            if any(m in SYSTEM_MOUNTS for m in mounts(n)):
                continue                     # sistemin kendi diski (USB'den acilis vb.)
            walk(n)
        return found

    # ---------------- bagla / cikar ----------------
    def mount(self, dev):
        """Salt okunur bagla; zaten bagliysa mevcut yolu dondur."""
        for d in self.list_devices():
            if d["dev"] == dev and d["mountpoint"]:
                mp = d["mountpoint"]
                if not mp.startswith(self._roots):
                    raise UsbError(f"{dev} {mp} altında bağlı; çıkarılabilir bellek yolu değil, "
                                   "kullanılmadı.")
                return mp
        rc, out, err = self._run(["udisksctl", "mount", "--no-user-interaction",
                                  "-b", dev, "-o", "ro"])
        if rc != 0:
            msg = (err or out or "").strip()
            if "NotAuthorized" in msg or "Not authorized" in msg:
                raise UsbError("USB bağlama izni yok (uygulama panel oturumunda çalışmalı; "
                               "SSH oturumundan bağlanamaz).")
            raise UsbError(f"USB bağlanamadı: {msg or rc}")
        m = re.search(r" at (.+?)\.?\s*$", (out or "").strip())
        mp = m.group(1) if m else ""
        if mp and not mp.startswith(self._roots):
            self.mounted_by_us[dev] = mp       # yine de cikarilabilsin
            raise UsbError(f"{dev} beklenmeyen yola bağlandı ({mp}); kullanılmadı.")
        if not mp:
            for d in self.list_devices():
                if d["dev"] == dev:
                    mp = d["mountpoint"]
        if not mp or not os.path.isdir(mp):
            raise UsbError("USB bağlandı ama bağlama yolu bulunamadı.")
        self.mounted_by_us[dev] = mp
        return mp

    def unmount_all(self):
        """Yalniz BIZIM bagladiklarimizi cikar. Donus: hata metinleri listesi."""
        errs = []
        for dev in list(self.mounted_by_us):
            rc, out, err = self._run(["udisksctl", "unmount", "--no-user-interaction", "-b", dev])
            if rc == 0:
                del self.mounted_by_us[dev]
            else:
                errs.append(f"{dev}: {(err or out or '').strip() or rc}")
        return errs

    # ---------------- tarama ----------------
    @staticmethod
    def find_stl(root, max_depth=MAX_DEPTH, limit=MAX_FILES):
        """root altinda .stl dosyalari: [{path, name, rel, size}] (ada gore sirali).
        macOS '._' kalinti dosyalari ve gizli/sistem klasorleri atlanir."""
        out = []
        root = os.path.abspath(root)
        base_depth = root.rstrip(os.sep).count(os.sep)
        for d, dirs, files in os.walk(root):
            depth = d.rstrip(os.sep).count(os.sep) - base_depth
            dirs[:] = sorted(x for x in dirs if not x.startswith(".") and x not in SKIP_DIRS) \
                if depth < max_depth else []
            for f in sorted(files):
                if f.startswith("._") or f.startswith(".") or not f.lower().endswith(".stl"):
                    continue
                p = os.path.join(d, f)
                try:
                    size = os.path.getsize(p)
                except OSError:
                    continue
                rel = os.path.relpath(d, root)
                out.append({"path": p, "name": f, "rel": "" if rel == "." else rel,
                            "size": size})
                if len(out) >= limit:
                    return out
        out.sort(key=lambda x: (x["rel"].lower(), x["name"].lower()))
        return out

    def scan(self):
        """Butun USB bolumlerini bagla ve STL'leri bul.
        Donus: (dosyalar, aygitlar, uyarilar). Hic aygit yoksa UsbError."""
        why = self.unavailable_reason()
        if why:
            raise UsbError(why)
        devs = self.list_devices()
        if not devs:
            raise UsbError("USB bellek bulunamadı. Belleği takıp birkaç saniye sonra "
                           "tekrar deneyin.")
        files, warns = [], []
        for d in devs:
            try:
                mp = self.mount(d["dev"])
            except UsbError as e:
                warns.append(str(e))
                continue
            for f in self.find_stl(mp):
                f["device"] = d["label"] or d["dev"]
                files.append(f)
        return files, devs, warns
