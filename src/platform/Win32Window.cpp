#include "platform/Win32Window.hpp"

Win32Window::Win32Window(int w, int h) : width(w), height(h) {}

Win32Window::~Win32Window()
{
    if (hwnd != nullptr)
    {
        DestroyWindow(hwnd);
        hwnd = nullptr;
    }
}

LRESULT CALLBACK Win32Window::WindowProc(HWND hwnd, UINT uMsg, WPARAM wParam, LPARAM lParam)
{
    Win32Window *window = nullptr;
    if (uMsg == WM_NCCREATE)
    {
        CREATESTRUCTW *cs = reinterpret_cast<CREATESTRUCTW *>(lParam);
        window = static_cast<Win32Window *>(cs->lpCreateParams);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(window));
    }
    else
    {
        window = reinterpret_cast<Win32Window *>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    }

    switch (uMsg)
    {
    case WM_SIZE:
        if (window != nullptr)
        {
            window->width = LOWORD(lParam);
            window->height = HIWORD(lParam);
            window->resized = true;
        }
        return 0;

    case WM_DESTROY:
        if (window != nullptr)
        {
            window->shouldClose = true;
        }
        PostQuitMessage(0);
        return 0;
    }

    return DefWindowProcW(hwnd, uMsg, wParam, lParam);
}

bool Win32Window::Create(HINSTANCE instance, int nCmdShow, const wchar_t *title)
{
    hInstance = instance;
    const wchar_t CLASS_NAME[] = L"FigtherJetSymWindowClass";

    WNDCLASSW wc = {};
    wc.lpfnWndProc = WindowProc;
    wc.hInstance = hInstance;
    wc.lpszClassName = CLASS_NAME;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);

    RegisterClassW(&wc);

    hwnd = CreateWindowExW(
        0,
        CLASS_NAME,
        title,
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        width,
        height,
        nullptr,
        nullptr,
        hInstance,
        this);

    if (hwnd == nullptr)
    {
        return false;
    }

    ShowWindow(hwnd, nCmdShow);
    return true;
}

void Win32Window::PollEvents()
{
    MSG msg = {};
    while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE))
    {
        if (msg.message == WM_QUIT)
        {
            shouldClose = true;
            break;
        }
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
}