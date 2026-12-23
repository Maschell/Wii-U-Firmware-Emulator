#include "options.h"

#include "common/exceptions.h"
#include "common/fileutils.h"
#include "common/logger.h"
#include "common/sys.h"

#include <cstring>
#include <cstdlib>


// PPC instructions per time base tick of the two --timing modes. fast: the
// ARM thread and the PPC threads are both busy at about 10 (measured:
// Aroma AutobootModule after 50 s, 5 needs 91 s, accurate 70 s).
static const uint32_t TIMING_ACCURATE = 20;
static const uint32_t TIMING_FAST = 10;
// free: only the start value, a PPC core changes it to follow the time of the
// ARM (PPCProcessor::followARM)
static const uint32_t TIMING_FREE = 1;


Options::Options() {
	autorun = false;
	statusInterval = 0;
	debugPort = 0;
	sdMode = ImageFile::MODE_OVERLAY;
	consoleDir = "files";
	dumpMode = ImageFile::MODE_OVERLAY;
	blankStorage = false;
	scanoutDump = false;
	window = false;
	gpuBackend = "sw";
	rtcPowerLoss = false;
	ppcInstrsPerTick = TIMING_ACCURATE;
	timeCoupling = true;
	coldbootTitleId = 0;
	idleSkip = false;
	nsslIgnoreClientPki = false;
}

bool Options::parse(int argc, const char *argv[]) {
	for (int i = 1; i < argc; i++) {
		const char *arg = argv[i];
		bool hasValue = i + 1 < argc;

		if (strcmp(arg, "--autorun") == 0) autorun = true;
		else if (strcmp(arg, "--status") == 0 && hasValue) {
			statusInterval = atoi(argv[++i]);
		}
		else if (strcmp(arg, "--script") == 0 && hasValue) {
			script = argv[++i];
		}
		else if (strcmp(arg, "--debug-port") == 0 && hasValue) {
			debugPort = atoi(argv[++i]);
		}
		else if (strcmp(arg, "--sd") == 0 && hasValue) {
			sdImage = argv[++i];
		}
		else if (strcmp(arg, "--sd-readonly") == 0) sdMode = ImageFile::MODE_READONLY;
		else if (strcmp(arg, "--sd-write-through") == 0) sdMode = ImageFile::MODE_WRITE_THROUGH;
		else if (strcmp(arg, "--console") == 0 && hasValue) {
			consoleDir = argv[++i];
			if (logDir.empty()) logDir = consoleFile("logs");
		}
		else if (strcmp(arg, "--log-dir") == 0 && hasValue) {
			logDir = argv[++i];
		}
		else if (strcmp(arg, "--dumps-write-through") == 0) dumpMode = ImageFile::MODE_WRITE_THROUGH;
		else if (strcmp(arg, "--blank-storage") == 0) blankStorage = true;
		else if (strcmp(arg, "--scanout-dump") == 0) scanoutDump = true;
		else if (strcmp(arg, "--window") == 0) window = true;
		else if (strcmp(arg, "--gpu") == 0 && hasValue) {
			gpuBackend = argv[++i];
			if (gpuBackend != "sw" && gpuBackend != "vk" && gpuBackend != "compare") return false;
		}
		else if (strcmp(arg, "--rtc-power-loss") == 0) rtcPowerLoss = true;
		else if (strcmp(arg, "--timing") == 0 && hasValue) {
			std::string mode = argv[++i];
			timeCoupling = true;
			if (mode == "accurate") ppcInstrsPerTick = TIMING_ACCURATE;
			else if (mode == "fast") ppcInstrsPerTick = TIMING_FAST;
			else if (mode == "free") {
				ppcInstrsPerTick = TIMING_FREE;
				timeCoupling = false;
			}
			else return false;
		}
		else if (strcmp(arg, "--idle-skip") == 0) idleSkip = true;
		else if (strcmp(arg, "--nssl-ignore-client-pki") == 0) nsslIgnoreClientPki = true;
		else if (strcmp(arg, "--otp") == 0 && hasValue) {
			otpFile = argv[++i];
		}
		else if (strcmp(arg, "--hdmi-edid") == 0 && hasValue) {
			hdmiEdidFile = argv[++i];
		}
		else if (strcmp(arg, "--replace-rpx") == 0 && hasValue) {
			std::string value = argv[++i];
			size_t sep = value.find('=');
			if (sep == std::string::npos || sep == 0 || sep + 1 == value.size()) return false;
			replaceRpxName = value.substr(0, sep);
			replaceRpxFile = value.substr(sep + 1);
		}
		else if (strcmp(arg, "--coldboot") == 0 && hasValue) {
			coldbootTitle = argv[++i];
			if (coldbootTitle != "menu" && coldbootTitle != "hs") {
				// 0005001010040200 or 00050010-10040200
				std::string hex = coldbootTitle;
				if (hex.size() == 17 && hex[8] == '-') hex.erase(8, 1);
				if (hex.size() != 16 || hex.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos) return false;
				coldbootTitleId = strtoull(hex.c_str(), nullptr, 16);
			}
		}
		else {
			return false;
		}
	}

	if (otpFile.empty()) {
		otpFile = consoleFile("otp.bin");
	}
	if (hdmiEdidFile.empty() && FileUtils::exists(consoleFile("hdmi_edid.bin"))) {
		hdmiEdidFile = consoleFile("hdmi_edid.bin");
	}
	if (logDir.empty()) {
		logDir = "logs";
	}
	return true;
}

// A console has either all three NAND dumps or none (set up without dumps,
// docs/SETUP_WITHOUT_DUMPS.md). Without dumps its storage is blank and
// only the overlays hold what it wrote.
void Options::findConsoleStorage() {
	if (blankStorage) return;

	const char *dumps[] = {"slc.bin", "slccmpt.bin", "mlc.bin"};
	std::string missing;
	int found = 0;
	for (const char *dump : dumps) {
		if (FileUtils::exists(consoleFile(dump))) found++;
		else {
			missing += " " + consoleFile(dump);
		}
	}

	if (found == 0) {
		Logger::info("%s has no NAND dumps, the storage is blank", consoleDir);
		blankStorage = true;
	}
	else if (found != 3) {
		runtime_error("Incomplete NAND dumps, missing:%s", missing);
	}
}

std::string Options::consoleFile(const std::string &name) const {
	return consoleDir + "/" + name;
}

std::string Options::logFile(const std::string &name) const {
	return logDir + "/" + name;
}

void Options::printUsage(const char *program) {
	Sys::out->write(
		"Usage: %s [options]\n"
		"    --autorun              run without waiting at the debugger prompt\n"
		"    --status <seconds>     print a status line every <seconds> seconds\n"
		"    --script <file>        run the debugger commands in <file> first\n"
		"    --debug-port <port>    accept debugger commands over TCP (127.0.0.1)\n"
		"    --sd <image>           insert an SD card backed by an image file\n"
		"                           (writes go into <image>.overlay)\n"
		"    --sd-readonly          the SD card is write protected\n"
		"    --sd-write-through     write directly into the SD image (dangerous)\n"
		"    --console <dir>        folder with the console's own files: otp.bin,\n"
		"                           seeprom.bin, the NAND dumps and the overlays\n"
		"                           (default files; without NAND dumps the storage\n"
		"                           is blank)\n"
		"    --dumps-write-through  write directly into the console's slc.bin,\n"
		"                           slccmpt.bin, mlc.bin and seeprom.bin (dangerous;\n"
		"                           by default writes go into <dump>.overlay)\n"
		"    --blank-storage        blank SLC, SLCCMPT and MLC even if the console\n"
		"                           has NAND dumps; only the written blocks are\n"
		"                           stored, in <console>/<name>.bin.overlay\n"
		"    --log-dir <dir>        folder for the logs and scanout dumps (default\n"
		"                           logs, with --console <console>/logs)\n"
		"    --scanout-dump         dump the TV/DRC scanout into <log dir>/scanout/\n"
		"    --window               show the TV and GamePad picture in a window, the\n"
		"                           keyboard drives the GamePad (Windows only)\n"
		"    --rtc-power-loss       the RTC lost its battery power before this power\n"
		"                           on (boot0 then loads boot1 from the SD card)\n"
		"    --otp <file>           the console's OTP (default <console>/otp.bin)\n"
		"    --hdmi-edid <file>     connect a TV to HDMI that has this EDID (128\n"
		"                           bytes per block; default <console>/hdmi_edid.bin\n"
		"                           if it exists, otherwise no TV is connected)\n"
		"    --timing <mode>        accurate (default): the PPC runs 20 instructions\n"
		"                           per time base tick as measured on the console;\n"
		"                           fast: 10, faster runs, the PPC looks slower to\n"
		"                           the guest; free: the PPC runs at host speed and\n"
		"                           its time follows the ARM: often the fastest,\n"
		"                           but the speed of the PPC depends on the host\n"
		"    --idle-skip            debug aid (HLE): an idle PPC core skips most of its\n"
		"                           yield syscalls (KeProcYieldCore of the retail\n"
		"                           5.5.x kernel) and only moves its time on\n"
		"    --replace-rpx <name>=<file>\n"
		"                           debug aid (HLE): the RPX <name> of the foreground\n"
		"                           application is read from <file> (safe.rpx=t.rpx\n"
		"                           runs t.rpx in place of Health & Safety)\n"
		"    --coldboot menu|hs|<title id>\n"
		"                           debug aid (HLE): IOS-MCP boots this title instead\n"
		"                           of default_title_id of system.xml; menu and hs\n"
		"                           keep the region of system.xml, a title id has 16\n"
		"                           hex digits (0005001010040200 or 00050010-10040200)\n"
		"    --nssl-ignore-client-pki\n"
		"                           debug aid (HLE): IOS-NSEC reports success when NSSL\n"
		"                           SetClientPKI fails (console set up without dumps,\n"
		"                           wrong SSL key in the OTP)\n",
		std::string(program)
	);
}
