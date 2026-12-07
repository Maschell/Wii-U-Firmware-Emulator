#pragma once

#include <atomic>
#include <thread>

#include <cstdint>


class ScanoutCapture;
class DRHDevice;


// Window with the live picture of the TV and the GamePad (--window). It only
// observes, like the scanout dumps: the pictures come from ScanoutCapture,
// which reads the scanout surfaces of the display controllers. The keyboard
// drives the emulated GamePad through the DRH (the same input as the
// debugger's pad command) while the window has the focus; the left mouse
// button on the GamePad picture touches its screen.
//
// The window runs on its own thread, so it keeps updating while the
// emulator is paused in the debugger. Closing it does not stop the emulator.
//
// Only implemented for Windows (Win32 GDI, no extra libraries). On other
// platforms start() prints a message and does nothing.
class LiveWindow {
public:
	LiveWindow(ScanoutCapture *scanout, DRHDevice *drh);
	~LiveWindow();

	void start();
	void stop();

private:
	void run();

	ScanoutCapture *scanout;
	DRHDevice *drh;

	std::thread thread;
	std::atomic<bool> running;
	void *handle; // HWND
};
