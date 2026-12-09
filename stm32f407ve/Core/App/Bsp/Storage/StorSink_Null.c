/* StorSink_Null.c
 * 黑洞记录后端：无卡时让业务继续运行，明确“数据被丢弃”，而不是静默失败。
 * 设计取舍：
 *   1. open/write/flush 返回成功，业务状态机不需要为无卡单独分支；
 *   2. size() 恒为 0，避免日志/历史按“文件已满”触发滚动；
 *   3. droppedBytes 只做计数，不缓存数据，RAM 占用固定且很小。
 */
#include "StorSink_Null.h"
#include <stddef.h>

static StorSinkNull_t *NullSelf(const StorSink_t *self)
{
    return (self != NULL) ? (StorSinkNull_t *)self->ctx : NULL;
}

static StorRet_t NullOpen(const StorSink_t *self, const char *path, uint8_t append)
{
    (void)path;
    (void)append;
    return (NullSelf(self) != NULL) ? STOR_OK : STOR_ERR;
}

static StorRet_t NullWrite(const StorSink_t *self, const void *buf, uint32_t len)
{
    StorSinkNull_t *ns = NullSelf(self);

    if ((ns == NULL) || ((buf == NULL) && (len != 0U)))
    {
        return STOR_ERR;
    }

    ns->droppedBytes += len;   /*溢出也无所谓：只用于排障计数*/
    return STOR_OK;
}

static StorRet_t NullFlush(const StorSink_t *self)
{
    return (NullSelf(self) != NULL) ? STOR_OK : STOR_ERR;
}

static void NullClose(const StorSink_t *self)
{
    (void)self;
}

static uint32_t NullSize(const StorSink_t *self)
{
    (void)self;
    return 0U;
}

void StorSinkNull_Init(StorSinkNull_t *ns, const char *name)
{
    if (ns == NULL)
    {
        return;
    }

    ns->sink.name = (name != NULL) ? name : "null";
    ns->sink.ctx  = ns;
    ns->sink.open = NullOpen;
    ns->sink.write = NullWrite;
    ns->sink.flush = NullFlush;
    ns->sink.close = NullClose;
    ns->sink.size  = NullSize;
    ns->droppedBytes = 0U;
}

uint32_t StorSinkNull_DroppedBytes(const StorSinkNull_t *ns)
{
    return (ns != NULL) ? ns->droppedBytes : 0U;
}
