#pragma once

#include <cstddef>
#include <cstdint>

namespace board
{
// クロック・IO電圧・DMA・デバッグ用シリアル（USB, 115200bps）を初期化する。最初に1回呼ぶ。
void init();

// 起動からの経過時間
uint32_t millis();
uint64_t micros();

void delayMs(uint32_t ms);

// K210 の SRAM は 0x80000000 からキャッシュ付き、0x40000000 からキャッシュなしで見える。
// カメラ(DVP)が DMA で書いた画像は、CPUキャッシュに古い内容が残っていることがあるので
// キャッシュなしのアドレスから読む。
template <typename T>
inline T *uncached(T *p)
{
    return reinterpret_cast<T *>(reinterpret_cast<uintptr_t>(p) - 0x40000000UL);
}

// DMA 用のアラインされたバッファを確保する（解放しない前提）
void *allocAligned(size_t size, size_t alignment);
} // namespace board
