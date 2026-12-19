/* 主机侧单测桩：临界区在单线程测试里空实现 */
#ifndef STUB_TASK_H
#define STUB_TASK_H

#define taskENTER_CRITICAL()    do { } while (0)
#define taskEXIT_CRITICAL()     do { } while (0)

#endif
