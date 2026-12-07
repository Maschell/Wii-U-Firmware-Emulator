#include "debugger/livewindow.h"
#include "debugger/scanout.h"

#include "hardware/drh.h"

#include "common/sys.h"

#include <chrono>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif


#ifdef _WIN32

static const wchar_t *WINDOW_CLASS = L"WiiUEmulatorLiveWindow";
static const int SCREEN_WIDTH = 854; // each screen at 16:9
static const int SCREEN_HEIGHT = 480;
static const std::chrono::milliseconds REFRESH_INTERVAL(33);

// Keyboard -> GamePad buttons (DRCInput bits)
struct KeyBinding {
	int key;
	uint32_t button;
};

static const KeyBinding KEY_BINDINGS[] = {
	{'A', 0x8000}, // A
	{'B', 0x4000}, // B
	{'X', 0x2000}, // X
	{'Y', 0x1000}, // Y
	{VK_LEFT, 0x800},
	{VK_RIGHT, 0x400},
	{VK_UP, 0x200},
	{VK_DOWN, 0x100},
	{'1', 0x80}, // ZL
	{'3', 0x40}, // ZR
	{'Q', 0x20}, // L
	{'E', 0x10}, // R
	{VK_RETURN, 0x8}, // plus
	{VK_BACK, 0x4}, // minus
	{'H', 0x2} // home
};

static uint32_t all_bound_buttons() {
	uint32_t mask = 0;
	for (const KeyBinding &binding : KEY_BINDINGS) mask |= binding.button;
	return mask;
}


// State shared between the window thread and the window procedure
struct WindowState {
	DRHDevice *drh;
	uint32_t keys;

	// Top-down 32 bpp BGRX pictures of both screens
	std::vector<uint32_t> pixels[2];
	uint32_t width[2];
	uint32_t height[2];
	std::string error[2];
};

static void update_input(WindowState *state, uint32_t keys) {
	if (keys == state->keys) return;
	state->keys = keys;

	DRCInput input = state->drh->input();
	input.buttons = (input.buttons & ~all_bound_buttons()) | keys;
	state->drh->set_input(input);
}

// The left mouse button on the GamePad half of the window touches the
// GamePad screen at that position
static void update_touch(HWND hwnd, WindowState *state, LPARAM lparam, bool down) {
	RECT client;
	GetClientRect(hwnd, &client);
	int half = client.right / 2;
	int width = client.right - half;

	DRCInput input = state->drh->input();
	input.touch = down;
	if (down && width > 0 && client.bottom > 0) {
		int x = (short)LOWORD(lparam) - half;
		int y = (short)HIWORD(lparam);
		input.touch_x = (x + 0.5f) / width;
		input.touch_y = (y + 0.5f) / client.bottom;
	}
	state->drh->set_input(input);
}

static void paint(HWND hwnd, WindowState *state) {
	PAINTSTRUCT ps;
	HDC dc = BeginPaint(hwnd, &ps);

	RECT client;
	GetClientRect(hwnd, &client);
	int half = client.right / 2;

	SetStretchBltMode(dc, HALFTONE);
	for (int screen = 0; screen < 2; screen++) {
		RECT area = {screen * half, 0, screen ? client.right : half, client.bottom};
		if (state->pixels[screen].empty()) {
			FillRect(dc, &area, (HBRUSH)GetStockObject(DKGRAY_BRUSH));
			SetBkMode(dc, TRANSPARENT);
			SetTextColor(dc, RGB(220, 220, 220));
			std::string text = std::string(screen ? "GamePad: " : "TV: ") + state->error[screen];
			DrawTextA(dc, text.c_str(), -1, &area, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
			continue;
		}

		BITMAPINFO info = {};
		info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
		info.bmiHeader.biWidth = state->width[screen];
		info.bmiHeader.biHeight = -(int)state->height[screen]; // top-down
		info.bmiHeader.biPlanes = 1;
		info.bmiHeader.biBitCount = 32;
		info.bmiHeader.biCompression = BI_RGB;
		StretchDIBits(
			dc, area.left, area.top, area.right - area.left, area.bottom - area.top,
			0, 0, state->width[screen], state->height[screen],
			state->pixels[screen].data(), &info, DIB_RGB_COLORS, SRCCOPY
		);
	}

	EndPaint(hwnd, &ps);
}

static LRESULT CALLBACK window_proc(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam) {
	WindowState *state = (WindowState *)GetWindowLongPtrW(hwnd, GWLP_USERDATA);
	switch (msg) {
		case WM_PAINT:
			if (state) {
				paint(hwnd, state);
				return 0;
			}
			break;

		case WM_ERASEBKGND:
			return 1;

		case WM_KEYDOWN:
		case WM_KEYUP:
			if (state) {
				uint32_t keys = state->keys;
				for (const KeyBinding &binding : KEY_BINDINGS) {
					if ((int)wparam == binding.key) {
						if (msg == WM_KEYDOWN) keys |= binding.button;
						else keys &= ~binding.button;
					}
				}
				update_input(state, keys);
				return 0;
			}
			break;

		case WM_LBUTTONDOWN:
			if (state) {
				RECT client;
				GetClientRect(hwnd, &client);
				if ((short)LOWORD(lparam) >= client.right / 2) {
					SetCapture(hwnd);
					update_touch(hwnd, state, lparam, true);
				}
				return 0;
			}
			break;

		case WM_MOUSEMOVE:
			if (state && GetCapture() == hwnd) {
				update_touch(hwnd, state, lparam, true);
				return 0;
			}
			break;

		case WM_LBUTTONUP:
			if (state && GetCapture() == hwnd) {
				ReleaseCapture();
				return 0;
			}
			break;

		case WM_CAPTURECHANGED:
			if (state) update_touch(hwnd, state, lparam, false);
			break;

		case WM_KILLFOCUS:
			if (state) update_input(state, 0);
			break;

		case WM_CLOSE:
			DestroyWindow(hwnd);
			return 0;

		case WM_DESTROY:
			PostQuitMessage(0);
			return 0;
	}
	return DefWindowProcW(hwnd, msg, wparam, lparam);
}

#endif


LiveWindow::LiveWindow(ScanoutCapture *scanout, DRHDevice *drh) {
	this->scanout = scanout;
	this->drh = drh;
	running = false;
	handle = nullptr;
}

LiveWindow::~LiveWindow() {
	stop();
}

void LiveWindow::start() {
#ifdef _WIN32
	if (running) return;
	running = true;
	thread = std::thread(&LiveWindow::run, this);
#else
	Sys::out->write("The live window (--window) is only implemented for Windows.\n");
#endif
}

void LiveWindow::stop() {
	running = false;
#ifdef _WIN32
	if (handle) PostMessageW((HWND)handle, WM_CLOSE, 0, 0);
#endif
	if (thread.joinable()) thread.join();
}

void LiveWindow::run() {
#ifdef _WIN32
	HINSTANCE instance = GetModuleHandleW(nullptr);

	WNDCLASSW wc = {};
	wc.lpfnWndProc = window_proc;
	wc.hInstance = instance;
	wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
	wc.lpszClassName = WINDOW_CLASS;
	RegisterClassW(&wc);

	RECT rect = {0, 0, SCREEN_WIDTH * 2, SCREEN_HEIGHT};
	DWORD style = WS_OVERLAPPEDWINDOW;
	AdjustWindowRect(&rect, style, FALSE);
	HWND hwnd = CreateWindowExW(
		0, WINDOW_CLASS, L"Wii U: TV | GamePad", style, CW_USEDEFAULT, CW_USEDEFAULT,
		rect.right - rect.left, rect.bottom - rect.top, nullptr, nullptr, instance, nullptr
	);
	if (!hwnd) {
		Sys::out->write("Failed to create the live window.\n");
		running = false;
		return;
	}

	WindowState state;
	state.drh = drh;
	state.keys = 0;
	for (int i = 0; i < 2; i++) {
		state.width[i] = 0;
		state.height[i] = 0;
	}
	SetWindowLongPtrW(hwnd, GWLP_USERDATA, (LONG_PTR)&state);
	handle = hwnd;
	ShowWindow(hwnd, SW_SHOW);

	auto next = std::chrono::steady_clock::now();
	std::vector<uint8_t> rgb;
	bool open = true;
	while (open) {
		MSG msg;
		while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
			if (msg.message == WM_QUIT) open = false;
			TranslateMessage(&msg);
			DispatchMessageW(&msg);
		}
		if (!open) break;

		auto now = std::chrono::steady_clock::now();
		if (now >= next) {
			next = now + REFRESH_INTERVAL;
			for (int screen = 0; screen < 2; screen++) {
				uint32_t width, height;
				std::string error;
				if (!scanout->capture_screen(screen, &rgb, &width, &height, &error)) {
					state.pixels[screen].clear();
					state.error[screen] = error;
					continue;
				}
				state.width[screen] = width;
				state.height[screen] = height;
				state.pixels[screen].resize((size_t)width * height);
				for (size_t i = 0; i < state.pixels[screen].size(); i++) {
					state.pixels[screen][i] = (rgb[i * 3] << 16) | (rgb[i * 3 + 1] << 8) | rgb[i * 3 + 2];
				}
			}
			InvalidateRect(hwnd, nullptr, FALSE);
		}
		MsgWaitForMultipleObjects(0, nullptr, FALSE, 5, QS_ALLINPUT);
	}

	update_input(&state, 0);
	DRCInput input = drh->input();
	input.touch = false;
	drh->set_input(input);
	handle = nullptr;
	running = false;
#endif
}
