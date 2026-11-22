/**
 * @file fault_trap.c
 * @brief HardFault handling for the FPB-RA6T3 port: make the power stage safe, keep a record, stay put.
 *
 * FSP's default handler is an endless loop that leaves the PWM outputs running at their last duties, and a main
 * stack overflow (MSP below MSPLIM) cannot even enter a C handler: stacking faults again and the core locks up.
 * Both are unacceptable with a motor attached, so the handler here
 *   1. is entered without touching the stack and moves MSP back to the top of the stack region,
 *   2. forces every GTIOC output to its disable level through POEG0 and drops the driver enable pin,
 *   3. stores the fault status registers in g_fault_record (readable over SWD; it survives until power-off),
 *   4. blinks LED2 fast forever. Recovery is a reset: the state that faulted cannot be trusted.
 *
 * MemManage, BusFault, UsageFault and SecureFault are not enabled separately, so they all escalate to HardFault.
 */
#include "hal_data.h"

#define AG_FAULT_RECORD_MAGIC 0xFA17C0DEu

typedef struct
{
    uint32_t magic;      /* AG_FAULT_RECORD_MAGIC once a fault has been trapped */
    uint32_t msp;        /* main stack pointer at fault entry (== MSPLIM after a stack overflow) */
    uint32_t msplim;
    uint32_t cfsr;       /* SCB->CFSR: UsageFault (bit 20 = STKOF), BusFault, MemManage status */
    uint32_t hfsr;       /* SCB->HFSR */
    uint32_t pc;         /* stacked return address, 0 when the frame is not readable */
    uint32_t lr;         /* stacked LR, 0 when the frame is not readable */
} ag_fault_record_t;

/* .noinit: not cleared by the C runtime, so the record of the previous run can be read after a reset as well. */
ag_fault_record_t g_fault_record BSP_PLACE_IN_SECTION(".noinit");

extern uint32_t __StackLimit;
extern uint32_t __StackTop;

void Ag_FaultTrap(uint32_t msp_at_fault);

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile
    (
        "mrs   r0, msp            \n"   /* argument: where the stack was */
        "ldr   r1, =__StackTop    \n"
        "msr   msp, r1            \n"   /* a full, valid stack for the C part */
        "b     Ag_FaultTrap       \n"
    );
}

__attribute__((noreturn, used)) void Ag_FaultTrap(uint32_t msp_at_fault)
{
    /* Power stage off first, with direct register writes (no driver state is trusted here). */
    R_GPT_POEG0->POEGG |= R_GPT_POEG0_POEGG_SSF_Msk;         /* software output-disable request */
    R_BSP_PinWrite(AG_PIN_DRV_ENABLE, BSP_IO_LEVEL_LOW);

    g_fault_record.magic  = AG_FAULT_RECORD_MAGIC;
    g_fault_record.msp    = msp_at_fault;
    g_fault_record.msplim = __get_MSPLIM();
    g_fault_record.cfsr   = SCB->CFSR;
    g_fault_record.hfsr   = SCB->HFSR;
    g_fault_record.pc     = 0u;
    g_fault_record.lr     = 0u;

    /* The exception frame is only meaningful when the whole of it lies inside the stack region. */
    uint32_t lo = (uint32_t) &__StackLimit;
    uint32_t hi = (uint32_t) &__StackTop;
    if ((msp_at_fault >= lo) && (msp_at_fault + 32u <= hi) && ((msp_at_fault & 3u) == 0u))
    {
        const uint32_t *frame = (const uint32_t *) msp_at_fault;
        g_fault_record.lr = frame[5];
        g_fault_record.pc = frame[6];
    }

    for (;;)
    {
        R_BSP_PinWrite(AG_PIN_LED2, BSP_IO_LEVEL_HIGH);
        R_BSP_SoftwareDelay(60u, BSP_DELAY_UNITS_MILLISECONDS);
        R_BSP_PinWrite(AG_PIN_LED2, BSP_IO_LEVEL_LOW);
        R_BSP_SoftwareDelay(60u, BSP_DELAY_UNITS_MILLISECONDS);
    }
}
