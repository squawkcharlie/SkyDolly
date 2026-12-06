/**
 * Sky Dolly - The Black Sheep for Your Flight Recordings
 *
 * Copyright (c) 2020 - 2025 Oliver Knoll
 *
 * MIT License
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of this
 * software and associated documentation files (the "Software"), to deal in the Software
 * without restriction, including without limitation the rights to use, copy, modify, merge,
 * publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons
 * to whom the Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all copies or
 * substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED *AS IS*, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
 * INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR
 * PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE
 * FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
 * OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */
#include <QtGlobal>
#include <QString>

#ifdef Q_OS_WIN
#include <windows.h>
#include <malloc.h>
#include <vector>
#endif

#include "System.h"

// PUBLIC

QString System::getUsername() noexcept
{
    // Windows environment
    QString username = qEnvironmentVariable("USERNAME");
    if (username.isEmpty()) {
        // Maybe better luck with the Mac/Linux environment
        username = qEnvironmentVariable("USER");
    }
    return username;
}

void System::releaseUnusedMemory() noexcept
{
#ifdef Q_OS_WIN
    // Return free blocks of the C runtime heap
    ::_heapmin();
    // Compact all process heaps (coalesces and decommits free blocks)
    const DWORD heapCount = ::GetProcessHeaps(0, nullptr);
    if (heapCount > 0) {
        std::vector<HANDLE> heaps(heapCount);
        const DWORD n = ::GetProcessHeaps(heapCount, heaps.data());
        for (DWORD i = 0; i < n && i < heapCount; ++i) {
            ::HeapCompact(heaps[i], 0);
        }
    }
    // Trim the working set: pages not used anymore are handed back to the OS
    ::SetProcessWorkingSetSize(::GetCurrentProcess(), static_cast<SIZE_T>(-1), static_cast<SIZE_T>(-1));
#endif
}
