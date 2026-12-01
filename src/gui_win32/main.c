#include <windows.h>

int app_run(HINSTANCE hi);

int WINAPI wWinMain(HINSTANCE hi, HINSTANCE hp, PWSTR cmd, int show) {
    (void)hp; (void)cmd; (void)show;
    return app_run(hi);
}