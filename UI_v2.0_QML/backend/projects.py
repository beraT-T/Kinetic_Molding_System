"""
Proje / parca deposu (v2.3) - saf Python (Qt'siz), birim test edilir.

Kalip birden fazla parcadan olusabilir: PROJE = ad + parca listesi. Her PARCA:
  - parca no : serbest metin (or. "P-01", "A3"), proje icinde benzersiz
               (buyuk/kucuk harf duyarsiz; Turkce i/I kurali ile)
  - dosya    : STL, proje klasorune KOPYALANIR (USB bellek cikarilinca proje bozulmaz)

Disk duzeni (kok varsayilan ~/kalip_projeler, KALIP_PROJECTS_DIR ile degisir):
  <kok>/<klasor>/proje.json
  <kok>/<klasor>/parcalar/<dosya>.stl
  <kok>/.son.json                  (son acilan proje; yalniz kolaylik)

proje.json:
  {"surum": 1, "ad": "...", "olusturma": "2026-11-28T10:00:00",
   "parcalar": [{"no": "P-01", "ad": "kubbe", "dosya": "parcalar/P-01_kubbe.stl",
                 "eklenme": "..."}]}

Yazma ATOMIK: gecici dosya + fsync + os.replace. Elektrik kesintisinde yarim JSON kalmaz
(makine paneli dugmeden kapatilabilir). Bozuk/okunamayan proje listede hata ile gosterilir,
hicbir sey varsayilmaz.

Operatore gorunen hata metinleri Turkce (dogru karakterlerle); kod yorumlari ASCII.
"""
import json
import os
import re
import shutil
import tempfile
import time

SCHEMA_VERSION = 1
PROJECT_FILE = "proje.json"
PARTS_DIR = "parcalar"
LAST_FILE = ".son.json"

NAME_MAX = 40
PART_NO_MAX = 16
PART_FILE_MAX_BYTES = 200 * 1024 * 1024      # 200 MB: makul STL siniri (Pi bellegi)

_TR_LETTERS = "ÇĞİÖŞÜçğıöşü"
_NAME_RE = re.compile(r"^[0-9A-Za-z" + _TR_LETTERS + r"][0-9A-Za-z" + _TR_LETTERS + r" ._\-]*$")
_PART_RE = re.compile(r"^[0-9A-Za-z" + _TR_LETTERS + r"][0-9A-Za-z" + _TR_LETTERS + r"._\-]*$")

_FOLD = str.maketrans({"ç": "c", "ğ": "g", "ı": "i", "ö": "o", "ş": "s", "ü": "u",
                       "Ç": "c", "Ğ": "g", "İ": "i", "Ö": "o", "Ş": "s", "Ü": "u"})


def default_root():
    return os.environ.get("KALIP_PROJECTS_DIR") or os.path.join(
        os.path.expanduser("~"), "kalip_projeler")


def now_iso():
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime())


def tr_key(s):
    """Turkce buyuk/kucuk harf duyarsiz karsilastirma anahtari (I/ı, İ/i)."""
    s = (s or "").strip().replace("I", "ı").replace("İ", "i")
    return s.lower()


def slug(s, maxlen=40):
    """Dosya/klasor adi: ASCII, kucuk harf, [a-z0-9_-]."""
    t = (s or "").translate(_FOLD).lower()
    t = re.sub(r"[^a-z0-9_-]+", "_", t).strip("_-")
    return (t or "x")[:maxlen]


def check_project_name(name):
    """"" = gecerli; aksi halde operatore sebep."""
    s = (name or "").strip()
    if not s:
        return "Proje adı boş."
    if len(s) > NAME_MAX:
        return f"Proje adı en fazla {NAME_MAX} karakter olmalı."
    if not _NAME_RE.match(s):
        return "Proje adında yalnız harf, rakam, boşluk, nokta, - ve _ kullanılabilir."
    return ""


def check_part_no(no):
    s = (no or "").strip()
    if not s:
        return "Parça no boş."
    if len(s) > PART_NO_MAX:
        return f"Parça no en fazla {PART_NO_MAX} karakter olmalı."
    if not _PART_RE.match(s):
        return "Parça no'da yalnız harf, rakam, nokta, - ve _ kullanılabilir (boşluk yok)."
    return ""


def atomic_write_json(path, obj):
    d = os.path.dirname(path)
    os.makedirs(d, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".tmp_", dir=d)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(obj, f, ensure_ascii=False, indent=2)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
        try:                                  # dizin girdisini de diske yaz
            dfd = os.open(d, os.O_RDONLY)
            try:
                os.fsync(dfd)
            finally:
                os.close(dfd)
        except OSError:
            pass
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


class ProjectError(Exception):
    """Operatore gosterilecek metinle hata."""


class ProjectStore:
    def __init__(self, root=None):
        self.root = os.path.abspath(root or default_root())

    # ---------------- yollar ----------------
    def _dir(self, pid):
        if not pid or "/" in pid or "\\" in pid or pid.startswith("."):
            raise ProjectError("Geçersiz proje kimliği.")
        return os.path.join(self.root, pid)

    def _json(self, pid):
        return os.path.join(self._dir(pid), PROJECT_FILE)

    # ---------------- okuma ----------------
    def _read(self, pid):
        p = self._json(pid)
        try:
            with open(p, encoding="utf-8") as f:
                raw = json.load(f)
        except FileNotFoundError:
            raise ProjectError("Proje bulunamadı.")
        except Exception as e:
            raise ProjectError(f"Proje dosyası okunamadı ({e.__class__.__name__}).")
        if not isinstance(raw, dict) or not isinstance(raw.get("ad"), str) or \
                not isinstance(raw.get("parcalar"), list):
            raise ProjectError("Proje dosyası biçimi geçersiz.")
        parts = []
        for x in raw["parcalar"]:
            if not (isinstance(x, dict) and isinstance(x.get("no"), str)
                    and isinstance(x.get("dosya"), str)):
                raise ProjectError("Proje dosyasında geçersiz parça kaydı var.")
            parts.append({"no": x["no"], "ad": str(x.get("ad") or ""),
                          "dosya": x["dosya"], "eklenme": str(x.get("eklenme") or "")})
        return {"surum": raw.get("surum", SCHEMA_VERSION), "ad": raw["ad"],
                "olusturma": str(raw.get("olusturma") or ""), "parcalar": parts}

    def list(self):
        """[{id, name, parts, modified, error}] - en son degisen ustte."""
        out = []
        if not os.path.isdir(self.root):
            return out
        for name in sorted(os.listdir(self.root)):
            d = os.path.join(self.root, name)
            if name.startswith(".") or not os.path.isdir(d):
                continue
            if not os.path.exists(os.path.join(d, PROJECT_FILE)):
                continue
            try:
                mt = os.path.getmtime(os.path.join(d, PROJECT_FILE))
            except OSError:
                mt = 0.0
            try:
                pr = self._read(name)
                out.append({"id": name, "name": pr["ad"], "parts": len(pr["parcalar"]),
                            "modified": mt, "error": ""})
            except ProjectError as e:
                out.append({"id": name, "name": name, "parts": 0, "modified": mt,
                            "error": str(e)})
        out.sort(key=lambda p: -p["modified"])
        return out

    def load(self, pid):
        """{id, name, created, parts:[{no, name, file, path, added, exists}]}"""
        pr = self._read(pid)
        d = self._dir(pid)
        parts = []
        for x in pr["parcalar"]:
            path = os.path.normpath(os.path.join(d, x["dosya"]))
            if not path.startswith(d + os.sep):
                raise ProjectError("Proje dosyasında klasör dışını gösteren parça yolu var.")
            parts.append({"no": x["no"], "name": x["ad"], "file": os.path.basename(path),
                          "path": path, "added": x["eklenme"], "exists": os.path.isfile(path)})
        return {"id": pid, "name": pr["ad"], "created": pr["olusturma"], "parts": parts}

    # ---------------- yazma ----------------
    def create(self, name):
        err = check_project_name(name)
        if err:
            raise ProjectError(err)
        name = name.strip()
        for p in self.list():
            if tr_key(p["name"]) == tr_key(name):
                raise ProjectError(f"Aynı adda proje var: {p['name']}.")
        os.makedirs(self.root, exist_ok=True)
        base = slug(name)
        pid, k = base, 2
        while os.path.exists(os.path.join(self.root, pid)):
            pid = f"{base}-{k}"
            k += 1
        os.makedirs(os.path.join(self.root, pid, PARTS_DIR))
        atomic_write_json(self._json(pid), {"surum": SCHEMA_VERSION, "ad": name,
                                            "olusturma": now_iso(), "parcalar": []})
        return pid

    def add_part(self, pid, part_no, src_path, part_name=None):
        """STL'i proje klasorune KOPYALA ve kaydet. Donus: eklenen parca (load bicimi)."""
        err = check_part_no(part_no)
        if err:
            raise ProjectError(err)
        part_no = part_no.strip()
        pr = self._read(pid)
        if any(tr_key(x["no"]) == tr_key(part_no) for x in pr["parcalar"]):
            raise ProjectError(f"Bu projede {part_no} numaralı parça zaten var.")
        if not src_path or not os.path.isfile(src_path):
            raise ProjectError("Kaynak dosya bulunamadı.")
        if not src_path.lower().endswith(".stl"):
            raise ProjectError("Yalnız .stl dosyası eklenebilir.")
        size = os.path.getsize(src_path)
        if size <= 0:
            raise ProjectError("Dosya boş.")
        if size > PART_FILE_MAX_BYTES:
            raise ProjectError(f"Dosya çok büyük ({size // (1024 * 1024)} MB; sınır "
                               f"{PART_FILE_MAX_BYTES // (1024 * 1024)} MB).")
        stem = os.path.splitext(os.path.basename(src_path))[0]
        d = self._dir(pid)
        pdir = os.path.join(d, PARTS_DIR)
        os.makedirs(pdir, exist_ok=True)
        fname = f"{slug(part_no, 16)}_{slug(stem)}.stl"
        k = 2
        while os.path.exists(os.path.join(pdir, fname)):
            fname = f"{slug(part_no, 16)}_{slug(stem)}-{k}.stl"
            k += 1
        dst = os.path.join(pdir, fname)
        tmp = dst + ".kopyalaniyor"
        try:
            shutil.copyfile(src_path, tmp)
            with open(tmp, "rb") as f:
                os.fsync(f.fileno())
            if os.path.getsize(tmp) != size:
                raise ProjectError("Kopyalama eksik kaldı (boyut tutmuyor).")
            os.replace(tmp, dst)
        except ProjectError:
            _rm(tmp)
            raise
        except OSError as e:
            _rm(tmp)
            raise ProjectError(f"Dosya kopyalanamadı: {e.strerror or e}")
        pr["parcalar"].append({"no": part_no, "ad": (part_name or stem)[:60],
                               "dosya": f"{PARTS_DIR}/{fname}", "eklenme": now_iso()})
        try:
            atomic_write_json(self._json(pid), _dump(pr))
        except OSError as e:
            _rm(dst)
            raise ProjectError(f"Proje kaydedilemedi: {e.strerror or e}")
        return next(p for p in self.load(pid)["parts"] if p["no"] == part_no)

    def remove_part(self, pid, part_no):
        pr = self._read(pid)
        keep, gone = [], None
        for x in pr["parcalar"]:
            if gone is None and tr_key(x["no"]) == tr_key(part_no):
                gone = x
            else:
                keep.append(x)
        if gone is None:
            raise ProjectError(f"{part_no} numaralı parça bulunamadı.")
        pr["parcalar"] = keep
        atomic_write_json(self._json(pid), _dump(pr))
        path = os.path.normpath(os.path.join(self._dir(pid), gone["dosya"]))
        if path.startswith(self._dir(pid) + os.sep):
            _rm(path)                     # kayit once silinir; dosya kalirsa zararsiz

    def suggest_part_no(self, pid):
        try:
            used = {tr_key(x["no"]) for x in self._read(pid)["parcalar"]}
        except ProjectError:
            used = set()
        n = 1
        while tr_key(f"P-{n:02d}") in used:
            n += 1
        return f"P-{n:02d}"

    # ---------------- son acilan ----------------
    def remember_last(self, pid):
        try:
            atomic_write_json(os.path.join(self.root, LAST_FILE), {"proje": pid})
        except OSError:
            pass

    def last(self):
        try:
            with open(os.path.join(self.root, LAST_FILE), encoding="utf-8") as f:
                pid = json.load(f).get("proje")
            if isinstance(pid, str) and os.path.exists(self._json(pid)):
                return pid
        except Exception:
            pass
        return None


def _dump(pr):
    return {"surum": SCHEMA_VERSION, "ad": pr["ad"], "olusturma": pr["olusturma"],
            "parcalar": [{"no": x["no"], "ad": x["ad"], "dosya": x["dosya"],
                          "eklenme": x["eklenme"]} for x in pr["parcalar"]]}


def _rm(path):
    try:
        os.unlink(path)
    except OSError:
        pass
