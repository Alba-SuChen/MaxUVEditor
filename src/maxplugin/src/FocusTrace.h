#pragma once

/// 焦点诊断日志：追加写入 %TEMP%\muv_focus_trace.log，用于定位 3ds Max 主窗口抢焦点的具体 API。
namespace muvtrace {

void log(const char* fmt, ...);

} // namespace muvtrace
