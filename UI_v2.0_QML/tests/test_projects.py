"""v2.3: proje / parca deposu, USB ice aktarma ve Controller entegrasyonu (donanimsiz)."""
import json
import os
import unittest

from support import Rig, write_box_stl, tmpdir, pump_events

from projects import ProjectStore, ProjectError, check_part_no, tr_key, slug
from usb_media import UsbMedia, UsbError


def stl(d, name="kubbe.stl", h=50.0):
    return write_box_stl(os.path.join(d, name), height=h)


class ProjectStoreTest(unittest.TestCase):
    def setUp(self):
        self.root = tmpdir()
        self.src = tmpdir()
        self.s = ProjectStore(self.root)

    def test_create_list_and_duplicate_name(self):
        pid = self.s.create("Kalıp A")
        self.assertEqual([p["name"] for p in self.s.list()], ["Kalıp A"])
        with self.assertRaises(ProjectError):
            self.s.create("KALIP a")          # Turkce buyuk/kucuk: ı/I
        self.assertTrue(os.path.isdir(os.path.join(self.root, pid, "parcalar")))

    def test_invalid_names(self):
        for bad in ("", "   ", "a/b", "../x", "x" * 41, ".gizli"):
            with self.assertRaises(ProjectError, msg=bad):
                self.s.create(bad)

    def test_add_part_copies_file_and_survives_source_removal(self):
        pid = self.s.create("P")
        src = stl(self.src)
        part = self.s.add_part(pid, "P-01", src)
        self.assertTrue(part["path"].startswith(os.path.join(self.root, pid)))
        os.unlink(src)                         # USB cikarildi
        pr = self.s.load(pid)
        self.assertEqual([p["no"] for p in pr["parts"]], ["P-01"])
        self.assertTrue(pr["parts"][0]["exists"])
        leftovers = [f for f in os.listdir(os.path.join(self.root, pid)) if f.startswith(".tmp")]
        self.assertEqual(leftovers, [])

    def test_duplicate_and_invalid_part_numbers(self):
        pid = self.s.create("P")
        self.s.add_part(pid, "P-01", stl(self.src))
        with self.assertRaises(ProjectError):
            self.s.add_part(pid, "p-01", stl(self.src, "b.stl"))
        for bad in ("", "P 01", "P/01", "-1", "x" * 17):
            self.assertTrue(check_part_no(bad), bad)
        self.assertEqual(check_part_no("A3"), "")
        self.assertEqual(check_part_no("Ç-1.2_b"), "")

    def test_non_stl_and_missing_rejected(self):
        pid = self.s.create("P")
        txt = os.path.join(self.src, "x.txt")
        with open(txt, "w") as f:
            f.write("x")
        with self.assertRaises(ProjectError):
            self.s.add_part(pid, "P-01", txt)
        with self.assertRaises(ProjectError):
            self.s.add_part(pid, "P-01", os.path.join(self.src, "yok.stl"))
        self.assertEqual(self.s.load(pid)["parts"], [])

    def test_remove_part_removes_file(self):
        pid = self.s.create("P")
        part = self.s.add_part(pid, "P-01", stl(self.src))
        self.s.remove_part(pid, "p-01")
        self.assertFalse(os.path.exists(part["path"]))
        self.assertEqual(self.s.load(pid)["parts"], [])

    def test_suggest_part_no(self):
        pid = self.s.create("P")
        self.assertEqual(self.s.suggest_part_no(pid), "P-01")
        self.s.add_part(pid, "P-01", stl(self.src))
        self.assertEqual(self.s.suggest_part_no(pid), "P-02")

    def test_corrupt_project_listed_with_error(self):
        pid = self.s.create("P")
        with open(os.path.join(self.root, pid, "proje.json"), "w") as f:
            f.write("{bozuk")
        lst = self.s.list()
        self.assertEqual(len(lst), 1)
        self.assertTrue(lst[0]["error"])
        with self.assertRaises(ProjectError):
            self.s.load(pid)

    def test_path_outside_project_rejected(self):
        pid = self.s.create("P")
        p = os.path.join(self.root, pid, "proje.json")
        with open(p, encoding="utf-8") as f:
            d = json.load(f)
        d["parcalar"].append({"no": "X", "ad": "x", "dosya": "../../etc/passwd"})
        with open(p, "w", encoding="utf-8") as f:
            json.dump(d, f)
        with self.assertRaises(ProjectError):
            self.s.load(pid)

    def test_last_project(self):
        self.assertIsNone(self.s.last())
        pid = self.s.create("P")
        self.s.remember_last(pid)
        self.assertEqual(ProjectStore(self.root).last(), pid)

    def test_helpers(self):
        self.assertEqual(tr_key("KALIP"), tr_key("kalıp"))
        self.assertEqual(tr_key("İZMİR"), tr_key("izmir"))
        self.assertEqual(slug("Kalıp Ön-1"), "kalip_on-1")


LSBLK = {
    "blockdevices": [
        {"name": "sda", "path": "/dev/sda", "label": None, "fstype": None, "size": 62914560000,
         "mountpoint": None, "rm": True, "hotplug": True, "tran": "usb", "type": "disk",
         "children": [
             {"name": "sda1", "path": "/dev/sda1", "label": "AyTaCHe", "fstype": "exfat",
              "size": 62914000000, "mountpoint": None, "rm": True, "hotplug": True,
              "tran": None, "type": "part"}]},
        {"name": "mmcblk0", "path": "/dev/mmcblk0", "label": None, "fstype": None,
         "size": 63864569856, "mountpoint": None, "rm": False, "hotplug": False,
         "tran": None, "type": "disk",
         "children": [
             {"name": "mmcblk0p2", "path": "/dev/mmcblk0p2", "label": "rootfs",
              "fstype": "ext4", "size": 1, "mountpoint": "/", "rm": False,
              "hotplug": False, "tran": None, "type": "part"}]},
    ]}


class FakeRunner:
    def __init__(self, mount_dir, lsblk=None, mount_rc=0, mount_err=""):
        self.mount_dir = mount_dir
        self.lsblk = lsblk if lsblk is not None else LSBLK
        self.mount_rc, self.mount_err = mount_rc, mount_err
        self.calls = []

    def __call__(self, argv, timeout_s=20):
        self.calls.append(list(argv))
        if argv[0] == "lsblk":
            return 0, json.dumps(self.lsblk), ""
        if argv[:2] == ["udisksctl", "mount"]:
            if self.mount_rc:
                return self.mount_rc, "", self.mount_err
            return 0, f"Mounted {argv[argv.index('-b') + 1]} at {self.mount_dir}\n", ""
        if argv[:2] == ["udisksctl", "unmount"]:
            return 0, "Unmounted\n", ""
        return 127, "", "?"


def usb(runner):
    import tempfile
    return UsbMedia(runner=runner, which=lambda c: "/usr/bin/" + c,
                    mount_roots=(os.path.realpath(tempfile.gettempdir()) + os.sep,
                                 tempfile.gettempdir() + os.sep))


class UsbMediaTest(unittest.TestCase):
    def setUp(self):
        self.mnt = tmpdir()
        os.makedirs(os.path.join(self.mnt, "kaliplar", "eski"))
        os.makedirs(os.path.join(self.mnt, "System Volume Information"))
        stl(self.mnt, "a.STL")
        stl(os.path.join(self.mnt, "kaliplar"), "b.stl")
        stl(os.path.join(self.mnt, "kaliplar", "eski"), "c.stl")
        stl(self.mnt, "._a.STL")                        # macOS kalintisi
        stl(os.path.join(self.mnt, "System Volume Information"), "x.stl")
        with open(os.path.join(self.mnt, "not.txt"), "w") as f:
            f.write("x")

    def test_lists_only_usb_partitions(self):
        devs = usb(FakeRunner(self.mnt)).list_devices()
        self.assertEqual([d["dev"] for d in devs], ["/dev/sda1"])
        self.assertEqual(devs[0]["label"], "AyTaCHe")
        self.assertEqual(devs[0]["fstype"], "exfat")

    def test_sd_card_is_never_usb(self):
        # Pi panel bulgusu: SD kart HOTPLUG=1/RM=1 gorunur ve / bagli; USB SAYILMAMALI
        d = json.loads(json.dumps(LSBLK))
        sd = d["blockdevices"][1]
        sd["hotplug"], sd["rm"] = "1", "1"
        devs = usb(FakeRunner(self.mnt, d)).list_devices()
        self.assertEqual([x["dev"] for x in devs], ["/dev/sda1"])
        d["blockdevices"] = [sd]
        with self.assertRaises(UsbError):
            usb(FakeRunner(self.mnt, d)).scan()          # USB yok -> "bulunamadi"

    def test_hotplug_without_usb_transport_ignored(self):
        d = json.loads(json.dumps(LSBLK))
        d["blockdevices"][0]["tran"] = None
        d["blockdevices"][0]["hotplug"] = True
        self.assertEqual(usb(FakeRunner(self.mnt, d)).list_devices(), [])

    def test_usb_disk_carrying_system_mount_excluded(self):
        d = json.loads(json.dumps(LSBLK))
        d["blockdevices"][0]["children"][0]["mountpoint"] = "/"     # USB'den acilis
        self.assertEqual(usb(FakeRunner(self.mnt, d)).list_devices(), [])

    def test_existing_mount_outside_media_rejected(self):
        d = json.loads(json.dumps(LSBLK))
        d["blockdevices"][0]["children"][0]["mountpoint"] = "/opt/x"
        u = usb(FakeRunner(self.mnt, d))
        files, devs, warns = u.scan()
        self.assertEqual(files, [])
        self.assertTrue(any("kullanılmadı" in w for w in warns), warns)

    def test_scan_mounts_read_only_and_finds_stl(self):
        r = FakeRunner(self.mnt)
        u = usb(r)
        files, devs, warns = u.scan()
        names = sorted(f["name"] for f in files)
        self.assertEqual(names, ["a.STL", "b.stl", "c.stl"])
        mount = [c for c in r.calls if c[:2] == ["udisksctl", "mount"]][0]
        self.assertIn("ro", mount[mount.index("-o") + 1])
        self.assertEqual(u.mounted_by_us, {"/dev/sda1": self.mnt})
        self.assertEqual(u.unmount_all(), [])
        self.assertEqual(u.mounted_by_us, {})

    def test_depth_limit(self):
        files = UsbMedia.find_stl(self.mnt, max_depth=1)
        self.assertNotIn("c.stl", [f["name"] for f in files])

    def test_no_device(self):
        with self.assertRaises(UsbError) as cm:
            usb(FakeRunner(self.mnt, {"blockdevices": []})).scan()
        self.assertIn("bulunamadı", str(cm.exception))

    def test_not_authorized_explained(self):
        u = usb(FakeRunner(self.mnt, mount_rc=1,
                           mount_err="Error mounting: GDBus.Error:org.freedesktop.UDisks2."
                                     "Error.NotAuthorized: Not authorized"))
        files, devs, warns = u.scan()
        self.assertEqual(files, [])
        self.assertTrue(any("SSH" in w for w in warns), warns)

    def test_missing_tools(self):
        u = UsbMedia(runner=FakeRunner(self.mnt), which=lambda c: None)
        self.assertIn("udisks2", u.unavailable_reason())
        with self.assertRaises(UsbError):
            u.scan()


class ControllerProjectTest(unittest.TestCase):
    def setUp(self):
        os.environ["KALIP_PROJECTS_DIR"] = tmpdir()
        self.src = tmpdir()
        self.r = Rig(modules=(1,))
        self.c = self.r.c

    def add(self, no, name="kubbe.stl", h=50.0):
        self.assertEqual(self.c.addPart(stl(self.src, name, h), no), "")
        self.assertTrue(pump_events(lambda: not self.c.projectBusy))
        self.assertFalse(self.c.projectMessageIsError, self.c.projectMessage)

    def select(self, no):
        self.assertEqual(self.c.selectPart(no), "")
        self.assertTrue(pump_events(lambda: self.c.modelState in ("ready", "error")))

    def test_project_part_flow(self):
        self.assertEqual(self.c.addPart(stl(self.src), "P-01"), "Önce bir proje açın.")
        self.assertEqual(self.c.createProject("Kalıp A"), "")
        self.assertEqual(self.c.projectName, "Kalıp A")
        self.add("P-01")
        self.add("P-02", "ust.stl", 80.0)
        self.assertEqual([p["no"] for p in self.c.projectParts], ["P-01", "P-02"])
        self.assertIn("zaten var", self.c.addPart(stl(self.src), "p-02"))
        self.select("P-02")
        self.assertEqual(self.c.modelState, "ready")
        self.assertEqual(self.c.partNo, "P-02")
        self.assertIn("P-02", self.c.modelName)
        plan = self.c.productionPlan
        self.assertEqual(plan["project"], "Kalıp A")
        self.assertEqual(plan["partNo"], "P-02")

    def test_switching_project_clears_loaded_part(self):
        self.c.createProject("A")
        self.add("P-01")
        self.select("P-01")
        self.assertEqual(self.c.createProject("B"), "")
        self.assertEqual(self.c.modelState, "idle")
        self.assertEqual(self.c.partNo, "")
        self.assertEqual(self.c.modelId, 0)
        self.assertEqual(list(self.c.gridData), [])

    def test_remove_loaded_part_clears_model(self):
        self.c.createProject("A")
        self.add("P-01")
        self.select("P-01")
        self.assertEqual(self.c.removePart("P-01"), "")
        self.assertEqual(self.c.modelState, "idle")
        self.assertEqual(self.c.projectParts, [])

    def test_part_change_blocked_during_operation(self):
        self.c.createProject("A")
        self.add("P-01")
        self.add("P-02")
        self.select("P-01")
        self.r.connect()
        self.r.discover()
        self.r.settle()
        self.c.startHomeAll()
        self.r.run(500)
        self.assertTrue(self.c.busy)
        self.assertIn("İşlem sürüyor", self.c.selectPart("P-02"))
        self.assertIn("İşlem sürüyor", self.c.removePart("P-01"))
        self.assertEqual(self.c.partNo, "P-01")

    def test_last_project_reopened_without_loading_part(self):
        self.c.createProject("A")
        self.add("P-01")
        self.select("P-01")
        c2 = Rig(modules=(1,)).c
        self.assertEqual(c2.projectName, "A")
        self.assertEqual(c2.modelState, "idle")

    def test_usb_scan_through_controller(self):
        mnt = tmpdir()
        stl(mnt, "a.stl")
        self.c._usb = usb(FakeRunner(mnt))
        self.c.usbScan()
        self.assertTrue(pump_events(lambda: self.c.usbState not in ("scanning",)))
        self.assertEqual(self.c.usbState, "ready")
        self.assertEqual([f["name"] for f in self.c.usbFiles], ["a.stl"])
        self.c.createProject("A")
        self.assertEqual(self.c.addPart(self.c.usbFiles[0]["path"], "P-01"), "")
        self.assertTrue(pump_events(lambda: not self.c.projectBusy))
        self.c.usbEject()
        self.assertTrue(pump_events(lambda: self.c.usbState == "idle"))
        self.assertIn("çıkarabilirsiniz", self.c.usbMessage)
        self.assertTrue(os.path.isfile(self.c._project["parts"][0]["path"]))

    def test_usb_error_reported(self):
        self.c._usb = UsbMedia(runner=FakeRunner(tmpdir()), which=lambda c: None)
        self.c.usbScan()
        self.assertTrue(pump_events(lambda: self.c.usbState == "error"))
        self.assertIn("udisks2", self.c.usbMessage)


if __name__ == "__main__":
    unittest.main()
