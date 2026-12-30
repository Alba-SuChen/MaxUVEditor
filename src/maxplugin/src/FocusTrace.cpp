#include "FocusTrace.h"

#include <windows.h>

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>

namespace muvtrace {

void log(const char* fmt, ...)
{
    wchar_t dir[MAX_PATH];
    const DWORD n = ::GetTempPathW(MAX_PATH, dir);
    if (n == 0 || n >= MAX_PATH) {
        return;
    }
    std::wstring path(dir);
    path += L"muv_focus_trace.log";

    FILE* fp = nullptr;
    if (_wfopen_s(&fp, path.c_str(), L"ab") != 0 || !fp) {
        return;
    }

    SYSTEMTIME st;
    ::GetLocalTime(&st);
    std::fprintf(fp, "[%02u:%02u:%02u.%03u] ", st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);

    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(fp, fmt, ap);
    va_end(ap);

    std::fputc('\n', fp);
    std::fclose(fp);
}

} // namespace muvtrace
