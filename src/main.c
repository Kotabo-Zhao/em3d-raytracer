#include <windows.h>

int gui_run(HINSTANCE hi);

int WINAPI wWinMain(HINSTANCE hi, HINSTANCE hp, PWSTR cmd, int show) {
    (void)hp; (void)cmd; (void)show;
    return gui_run(hi);
}