"""Fa sul file compilato gli stessi controlli del monitor, piu' quelli sulla memoria. Se qualcosa non torna non si pubblica."""
import hashlib, struct, sys
da, boot = sys.argv[1], sys.argv[2]
app = open(f"{da}/monitor_aria.ino.bin", "rb").read()
avvio = open(f"{da}/monitor_aria.ino.bootloader.bin", "rb").read()
parti = open(f"{da}/monitor_aria.ino.partitions.bin", "rb").read()
voci = {}
for i in range(0, len(parti), 32):
    if parti[i:i + 2] == b"\xaa\x50":
        voci[parti[i + 12:i + 28].strip(b"\0").decode()] = struct.unpack("<II", parti[i + 4:i + 12])
prove = {
    "immagine per ESP32-S3": app[0] == 0xE9 and struct.unpack("<H", app[12:14])[0] == 9,
    "scheda descrittiva": app[32:36] == b"\x32\x54\xcd\xab",
    "marca di aria": b"@aria-espink36" in app,
    "impronta SHA-256": hashlib.sha256(app[:-32]).digest() == app[-32:],
    "indirizzo degli aggiornamenti": b"https://lucabia00.github.io/aria/" in app,
    "bootloader al suo posto": avvio[0] == 0xE9 and len(avvio) <= 0x8000,
    "il bootloader non passa per firmware": avvio[32:36] != b"\x32\x54\xcd\xab",
    "prima meta' a 0x10000": voci.get("app0", (0, 0)) == (0x10000, 0x300000),
    "seconda meta' uguale": voci.get("app1", (0, 0)) == (0x310000, 0x300000),
    "otadata a 0xe000": voci.get("otadata", (0, 0))[0] == 0xE000,
    "zona per lo storico": voci.get("storia", (0, 0)) == (0x610000, 0x40000),
    "boot_app0": len(open(boot, "rb").read()) == 0x2000,
}
for nome, ok in prove.items():
    print("ok " if ok else "NO ", nome)
print(voci)
sys.exit(0 if all(prove.values()) else 1)
