# Setting up a console without NAND dumps

`scripts/setup_console.py` builds a new emulated Wii U without SLC, SLCCMPT,
MLC or SEEPROM dumps: it creates the console files, writes boot1 to the
blank SLC with minute and lets MCP install the system titles from an SD
card. Afterwards the emulator boots the console like a new one from the
factory.

## What you need

None of these files are part of this repository.

| File | Content |
|---|---|
| `files/boot0.bin` | boot0, dumped from a console (minute: "Dump boot0") |
| `files/espresso_key.bin` | Espresso ancast key (as in the README) |
| `setup/otp_donor.bin` | OTP of any retail Wii U (1024 bytes) |
| `setup/fw.img` | `/code/fw.img` of title `00050010-1000400A`, encrypted as on the console |
| `setup/minute/boot1.img`, `setup/minute/fw.img` | [minute_minute](https://github.com/StroopwafelCFW/minute_minute/releases) |
| `setup/ios_plugins/00core.ipx` | [stroopwafel](https://github.com/StroopwafelCFW/stroopwafel/releases) |
| `setup/ios_plugins/5drsetup.ipx` | [wafel_recovery_setup](https://github.com/jan-hofmeier/wafel_recovery_setup/releases) |
| `setup/titles/` | system titles as downloaded from the NUS (`title.tmd`, `title.tik`, `*.app`, `*.h3`), one folder per title |

The titles are those of
[MLCRestorerDownloader's titles.json](https://github.com/Xpl0itU/MLCRestorerDownloader/blob/main/titles.json):
SLC `All`, MLC `All` and the MLC titles of one region (exactly one Wii U
Menu). boot1 (`00050010-10000100`) is needed too; the script decrypts it
and minute writes it to the SLC.

From the donor OTP only the keys that are the same on every retail console
are copied (common key, Starbuck ancast key, boot1 key, vWii/Wii keys, SSL
master key). All console specific keys are new random keys, so the console
has no valid device certificate and online services do not work.

## Setup

```
python3 scripts/setup_console.py --console consoles/new
```

(`py -3` on Windows.) The script refuses a folder that already holds a
console. It takes 10 to 20 minutes:

1. writes `<console>/otp.bin`, `seeprom.bin` and `otp_setup.bin`,
2. decrypts boot1 and checks it against the TMD,
3. builds a FAT32 SD image with minute, the IOSU plugins, boot1 and the
   titles,
4. starts the emulator with `--blank-storage --rtc-power-loss --otp
   <console>/otp_setup.bin` and presses the console's buttons over the
   debugger port: minute restores boot1 to the SLC and boots IOSU with
   wafel_recovery_setup, which formats the MLC and SLCCMPT and installs
   all titles,
5. stops the emulator after "System update was successful" and deletes
   the SD image (`--keep-sd` keeps it).

The logs of the setup run are in `<console>/logs/setup/`.

`otp_setup.bin` has the same keys as `otp.bin` but security level
"factory", so boot0 loads minute's boot1 from the SD card without checking
its signature. Only the setup run uses it; the console itself runs with the
retail OTP.

## Using the console

```
./main --console consoles/new
```

The console folder has no `slc.bin`, `slccmpt.bin` and `mlc.bin`; everything
the console wrote is in `slc.bin.overlay`, `slccmpt.bin.overlay`,
`mlc.bin.overlay` and `seeprom.bin.overlay`. Copy the folder to back up a
console, copy it back to return to that state.
