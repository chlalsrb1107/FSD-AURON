#include "S32K144.h"
#include "dxl_manual.h"
static uint32_t auron_fircdiv2_hz(void)
{
    const unsigned divider = (SCG->FIRCDIV >> 8) & 7u;
    if (!(SCG->FIRCCSR & SCG_FIRCCSR_FIRCVLD_MASK) || divider == 0u) return 0u;
    return 48000000u >> (divider - 1u);
}

/* This driver owns ONLY LPUART2 / PTA9. Keep the existing telemetry UART. */
enum { FIFO_SIZE = 128u, FIFO_MASK = FIFO_SIZE - 1u };
static uint8_t rx[FIFO_SIZE], tx[FIFO_SIZE];
static volatile unsigned rd, wr, tx_rd, tx_wr;
static volatile bool sending;
static bool configured;
static uint32_t configured_clock;
volatile DxlDebug dxl_debug;
/* 0: original; 1: preserve TX-time RX; 2: also service TC before RX. */
volatile uint32_t turnaround_mode;
volatile uint32_t rx_trace_stat[128], rx_trace_ctrl[128], rx_trace_txleft[128];

/* S32DS GNU ARM compiler. Tests provide alternatives; no global IRQ mask used. */
static void irq_lock(void)
{
    const unsigned irq = LPUART2_RxTx_IRQn;
    S32_NVIC->ICER[irq / 32u] = 1u << (irq % 32u);
#if defined(__arm__) || defined(__thumb__)
    __asm volatile ("dsb" ::: "memory");
    __asm volatile ("isb" ::: "memory");
#else
    __asm volatile ("" ::: "memory");
#endif
}

static void irq_unlock(void)
{
#if defined(__GNUC__)
    __asm volatile ("" ::: "memory");
#endif
    const unsigned irq = LPUART2_RxTx_IRQn;
    if (!DXL_POLLING) S32_NVIC->ISER[irq / 32u] = 1u << (irq % 32u);
}

static uint32_t receive_ctrl(void)
{
    return LPUART_CTRL_LOOPS_MASK | LPUART_CTRL_RSRC_MASK |
           LPUART_CTRL_RE_MASK | LPUART_CTRL_TE_MASK | LPUART_CTRL_RIE_MASK;
}

void dxl_uart_snapshot(void)
{
    dxl_debug.scg_fircdiv = SCG->FIRCDIV;
    dxl_debug.pcc_lpuart2 = PCC->PCCn[PCC_LPUART2_INDEX];
    dxl_debug.uart_ctrl = LPUART2->CTRL;
    dxl_debug.uart_stat = LPUART2->STAT;
    dxl_debug.uart_baud = LPUART2->BAUD;
    dxl_debug.pcr9 = PORTA->PCR[9];
    dxl_debug.clock_hz = auron_fircdiv2_hz();
    const unsigned irq = LPUART2_RxTx_IRQn;
    dxl_debug.irq_enabled = (S32_NVIC->ISER[irq / 32u] >> (irq % 32u)) & 1u;
    dxl_debug.irq_pending = (S32_NVIC->ISPR[irq / 32u] >> (irq % 32u)) & 1u;
    dxl_debug.polling_mode = DXL_POLLING;
}

static void uart_service(void)
{
    LPUART_Type *const u = LPUART2;
    const uint32_t stat = u->STAT;
    if (turnaround_mode == 2u && (u->CTRL & LPUART_CTRL_TCIE_MASK) &&
        (stat & LPUART_STAT_TC_MASK)) {
        u->CTRL &= ~(LPUART_CTRL_TCIE_MASK | LPUART_CTRL_TXDIR_MASK);
        sending = false;
        dxl_debug.ctrl_after_tx = u->CTRL;
        ++dxl_debug.tx_done;
    }
    const uint32_t errors = LPUART_STAT_OR_MASK | LPUART_STAT_FE_MASK |
                            LPUART_STAT_NF_MASK | LPUART_STAT_PF_MASK;
    if (stat & errors) {
        ++dxl_debug.rx_errors;
        dxl_debug.last_error_stat = stat;
        if (stat & LPUART_STAT_OR_MASK) ++dxl_debug.overrun_errors;
        if (stat & LPUART_STAT_FE_MASK) ++dxl_debug.framing_errors;
        if (stat & LPUART_STAT_NF_MASK) ++dxl_debug.noise_errors;
        if (stat & LPUART_STAT_PF_MASK) ++dxl_debug.parity_errors;
        if (stat & LPUART_STAT_RDRF_MASK) (void)u->DATA;
        u->STAT = stat & errors;
    } else if (stat & LPUART_STAT_RDRF_MASK) {
        const uint8_t byte = (uint8_t)u->DATA;
        ++dxl_debug.rx_bytes;
        rx_trace_stat[dxl_debug.rx_trace_count & 127u] = stat;
        rx_trace_ctrl[dxl_debug.rx_trace_count & 127u] = u->CTRL;
        rx_trace_txleft[dxl_debug.rx_trace_count & 127u] = tx_wr - tx_rd;
        dxl_debug.rx_trace[dxl_debug.rx_trace_count & 127u] = byte;
        ++dxl_debug.rx_trace_count;
        if (sending) ++dxl_debug.rx_during_tx;
        if (!sending || turnaround_mode != 0u) {
            const unsigned next = (wr + 1u) & FIFO_MASK;
            if (next == rd) ++dxl_debug.rx_overflows;
            else { rx[wr] = byte; wr = next; }
        }
    }
    if ((u->CTRL & LPUART_CTRL_TIE_MASK) && (stat & LPUART_STAT_TDRE_MASK)) {
        if (tx_rd != tx_wr) {
            u->DATA = tx[tx_rd];
            tx_rd = (tx_rd + 1u) & FIFO_MASK;
        }
        if (tx_rd == tx_wr) {
            u->CTRL = (u->CTRL & ~LPUART_CTRL_TIE_MASK) | LPUART_CTRL_TCIE_MASK;
        }
    }
    if ((u->CTRL & LPUART_CTRL_TCIE_MASK) && (u->STAT & LPUART_STAT_TC_MASK)) {
        /* TC includes the final stop bit. TDRE alone is insufficient. */
        u->CTRL &= ~(LPUART_CTRL_TCIE_MASK | LPUART_CTRL_TXDIR_MASK);
        sending = false;
        dxl_debug.ctrl_after_tx = u->CTRL;
        ++dxl_debug.tx_done;
    }
}

void LPUART2_RxTx_IRQHandler(void)
{
    ++dxl_debug.irq_entries;
    uart_service();
}
void dxl_uart_poll(void)
{
    if (DXL_POLLING) {
        ++dxl_debug.poll_calls;
        uart_service();
        return;
    }
    const uint32_t status = LPUART2->STAT;
    const uint32_t ctrl = LPUART2->CTRL;
    const bool ready = (status & (LPUART_STAT_RDRF_MASK | LPUART_STAT_OR_MASK |
                                 LPUART_STAT_FE_MASK | LPUART_STAT_NF_MASK | LPUART_STAT_PF_MASK)) ||
                       ((status & LPUART_STAT_TDRE_MASK) && (ctrl & LPUART_CTRL_TIE_MASK)) ||
                       ((status & LPUART_STAT_TC_MASK) && (ctrl & LPUART_CTRL_TCIE_MASK));
    if (!ready) return;
    irq_lock();
    ++dxl_debug.poll_calls;
    uart_service();
    irq_unlock();
}

bool dxl_uart_idle(void)
{
    return !sending && tx_rd == tx_wr;
}

int dxl_uart_read(void)
{
    if (rd == wr) return -1;
    const int byte = rx[rd];
    rd = (rd + 1u) & FIFO_MASK;
    return byte;
}

bool dxl_uart_write(const uint8_t *data, unsigned size)
{
    if (!configured || !data || size == 0u || size >= FIFO_SIZE || !dxl_uart_idle())
        return false;
    if (auron_fircdiv2_hz() != configured_clock) {
        dxl_debug.phase = DXL_PHASE_CLOCK_ERROR;
        return false;
    }
    /* Only one outstanding request; this function is called from main, not ISR. */
    irq_lock();
    rd = wr; /* Drop bytes from the preceding transaction before driving the bus. */
    if (LPUART2->STAT & LPUART_STAT_RDRF_MASK) (void)LPUART2->DATA;
    tx_rd = 0u;
    for (unsigned i = 0; i < size; ++i) tx[i] = data[i];
    tx_wr = size;
    sending = true;
    ++dxl_debug.sent;
    dxl_debug.tx_size = size;
    for (unsigned i = 0; i < size && i < 32u; ++i) dxl_debug.tx_packet[i] = data[i];
    LPUART2->CTRL = (LPUART2->CTRL & ~LPUART_CTRL_TCIE_MASK) |
                   LPUART_CTRL_TXDIR_MASK | LPUART_CTRL_TIE_MASK;
    irq_unlock();
    return true;
}

bool dxl_uart_set_baud(uint32_t baud)
{
    if (!dxl_uart_idle() || baud == 0u) return false;
    const uint32_t clock_hz = auron_fircdiv2_hz();
    dxl_debug.baud = baud;
    dxl_debug.clock_hz = clock_hz;
    unsigned best_osr = 0u, best_sbr = 0u;
    uint32_t best_error = UINT32_MAX, best_actual = 0u;
    /* OSR >= 8 avoids BOTHEDGE requirements. Covers the four scan rates. */
    for (unsigned osr = 8u; osr <= 32u; ++osr) {
        const uint32_t denominator = baud * osr;
        if (denominator / osr != baud || denominator == 0u) continue;
        unsigned sbr = (clock_hz + denominator / 2u) / denominator;
        if (sbr == 0u) sbr = 1u;
        if (sbr > 8191u) continue;
        const uint32_t actual = clock_hz / (osr * sbr);
        const uint32_t error = actual > baud ? actual - baud : baud - actual;
        if (error < best_error || (error == best_error && osr > best_osr)) {
            best_error = error; best_osr = osr; best_sbr = sbr; best_actual = actual;
        }
    }
    if (clock_hz == 0u || best_osr == 0u || best_error > baud / 50u) {
        configured = false;
        dxl_debug.phase = DXL_PHASE_CLOCK_ERROR;
        return false;
    }
    irq_lock();
    LPUART2->CTRL = 0u;
    rd = wr = tx_rd = tx_wr = 0u;
    sending = false;
    /* FIFOs stay disabled; use software rings and one-byte interrupts. */
    LPUART2->FIFO = LPUART_FIFO_RXFLUSH_MASK | LPUART_FIFO_TXFLUSH_MASK;
    LPUART2->BAUD = LPUART_BAUD_OSR(best_osr - 1u) | LPUART_BAUD_SBR(best_sbr);
    LPUART2->STAT = LPUART_STAT_OR_MASK | LPUART_STAT_FE_MASK |
                    LPUART_STAT_NF_MASK | LPUART_STAT_PF_MASK;
    configured_clock = clock_hz;
    dxl_debug.actual_baud = best_actual;
    configured = true;
    LPUART2->CTRL = receive_ctrl();
    const unsigned irq = LPUART2_RxTx_IRQn;
    S32_NVIC->ICPR[irq / 32u] = 1u << (irq % 32u);
    irq_unlock();
    return true;
}

void dxl_uart_abort(void)
{
    irq_lock();
    LPUART2->CTRL = 0u;
    LPUART2->FIFO = LPUART_FIFO_RXFLUSH_MASK | LPUART_FIFO_TXFLUSH_MASK;
    rd = wr = tx_rd = tx_wr = 0u;
    sending = false;
    if (configured) LPUART2->CTRL = receive_ctrl();
    irq_unlock();
}

void dxl_uart_init(void)
{
    PCC->PCCn[PCC_PORTA_INDEX] |= PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_LPUART2_INDEX] &= ~PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_LPUART2_INDEX] = PCC_PCCn_PCS(3) | PCC_PCCn_CGC_MASK;
    PORTA->PCR[9] = PORT_PCR_MUX(2) | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK;
    S32_NVIC->IP[LPUART2_RxTx_IRQn] = (uint8_t)(5u << 4);
    rd = wr = tx_rd = tx_wr = 0u;
    sending = configured = false;
    (void)dxl_uart_set_baud(57600u);
    dxl_uart_snapshot();
}
