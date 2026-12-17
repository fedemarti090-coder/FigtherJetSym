#pragma once

#ifndef UNICODE
#define UNICODE
#endif

#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>
#include <cstdint>

class Win32Window
{
private:
    HWND hwnd = nullptr;
    HINSTANCE hInstance = nullptr;
    int width = 1280;
    int height = 720;
    bool resized = false;
    bool shouldClose = false;

    static LRESULT CALLBACK WindowProc(HWND hwnd, UINT uMsg, WPARAM wParam, LPARAM lParam);

public:
    Win32Window(int w, int h);
    ~Win32Window();

    bool Create(HINSTANCE instance, int nCmdShow, const wchar_t* title);
    void PollEvents();

    HWND GetHandle() const { return hwnd; }
    HINSTANCE GetInstance() const { return hInstance; }
    int GetWidth() const { return width; }
    int GetHeight() const { return height; }
    bool IsMinimized() const { return width == 0 || height == 0; }
    bool WasResized() const { return resized; }
    void ResetResizedFlag() { resized = false; }
    bool ShouldClose() const { return shouldClose; }
};