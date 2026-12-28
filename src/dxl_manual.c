#include "dxl_manual.h"

enum { MX_CAP = 96 };
typedef struct { uint8_t id, error, data[64]; unsigned size; } MxReply;

/* Protocol codec from the MX28AT handoff. */
static uint16_t mx_crc(const uint8_t *p,unsigned n)
{
    uint16_t c=0;
    for(unsigned i=0;i<n;++i) {
        c^=(uint16_t)p[i]<<8;
        for(unsigned k=0;k<8;++k) c=(c&0x8000u)?(uint16_t)((c<<1)^0x8005u):(uint16_t)(c<<1);
    }
    return c;
}
static unsigned mx_packet(uint8_t protocol,uint8_t id,uint8_t inst,const uint8_t *args,unsigned n,uint8_t out[MX_CAP])
{
    if(n>48 || (n && !args)) return 0;
    out[0]=out[1]=255;
    if(protocol==1) {
        out[2]=id; out[3]=(uint8_t)(n+2); out[4]=inst;
        unsigned sum=id+n+2+inst;
        for(unsigned i=0;i<n;++i) {out[5+i]=args[i];sum+=args[i];}
        out[n+5]=(uint8_t)~sum; return n+6;
    }
    if(protocol!=2) return 0;
    out[2]=253;out[3]=0;out[4]=id;
    unsigned j=7;
    for(unsigned i=0;i<=n;++i) {
        out[j++]=i?args[i-1]:inst;
        if(j>=10 && out[j-3]==255 && out[j-2]==255 && out[j-1]==253) out[j++]=253;
    }
    unsigned len=j-7+2;out[5]=(uint8_t)len;out[6]=(uint8_t)(len>>8);
    uint16_t crc=mx_crc(out,j);out[j++]=(uint8_t)crc;out[j++]=(uint8_t)(crc>>8);
    return j;
}
static bool mx_reply(uint8_t protocol,const uint8_t *p,unsigned n,MxReply *r)
{
    if(n<6 || p[0]!=255 || p[1]!=255) return false;
    if(protocol==1) {
        if(p[2]>253 || p[3]<2 || (unsigned)p[3]+4!=n || n-6>64) return false;
        unsigned sum=0;for(unsigned i=2;i<n;++i) sum+=p[i];
        if((sum&255)!=255) return false;
        r->id=p[2];r->error=p[4];r->size=n-6;
        for(unsigned i=0;i<r->size;++i) r->data[i]=p[5+i];
        return true;
    }
    if(protocol!=2 || n<11 || p[2]!=253 || p[3] || p[4]>252 ||
       (unsigned)(p[5]|((unsigned)p[6]<<8))+7!=n ||
       mx_crc(p,n-2)!=(uint16_t)(p[n-2]|((unsigned)p[n-1]<<8))) return false;
    uint8_t body[66];unsigned j=0;
    for(unsigned i=7;i<n-2;++i) {
        if(j>=sizeof(body)) return false;
        body[j++]=p[i];
        if(j>=3 && body[j-3]==255 && body[j-2]==255 && body[j-1]==253) {
            if(i+1>=n-2 || p[i+1]!=253) return false;
            ++i;
        }
    }
    if(j<2 || body[0]!=0x55) return false;
    r->id=p[4];r->error=body[1];r->size=j-2;
    for(unsigned i=0;i<r->size;++i) r->data[i]=body[i+2];
    return true;
}


enum Result { WAITING, SUCCESS, FAILURE };
enum Phase { SCAN, PING, MODEL, OFF, WATCHDOG_OFF, MANUAL_TORQUE, MANUAL_POSITION,
             SETUP, TRACK, TRACK_POSITION, TRACK_TORQUE };
enum ExchangeFailure { NO_EXCHANGE_FAILURE, TX_START_FAILURE, MOTOR_STATUS_ERROR, REPLY_TIMEOUT };
enum { REPLY_MS = 30, WRITE_SETTLE_MS = 4, SAMPLE_MS = 50, RETRY_MS = 100,
       MANUAL_SPAN = 1024, AUTO_SPAN = 341, DEADZONE = 16 };

MxSteering mx_steering;
static const uint32_t rates[] = {57600, 1000000, 115200, 9600, 19200, 500000, 400000,
                                 250000, 200000, 2000000, 3000000};
static enum Phase phase;
static unsigned rate_index, candidate, step;
static uint8_t protocol, id;
static bool extended_scan, modern, transaction, settling, verifying;
static bool auto_fault, watchdog_owned;
static uint32_t next_at, sent_at, settle_at, sampled_at;
static uint8_t rx[MX_CAP];
static unsigned rx_size;
static uint32_t lower, upper, limit, hold, target;
static int steering_direction = 1;
static enum ExchangeFailure exchange_failure;
static volatile struct {
    enum Phase phase;
    enum ExchangeFailure exchange_failure;
    unsigned setup_step;
    uint32_t at_ms, reported_value, target, overrun_errors, timeouts;
    uint8_t motor_status;
} mx_auto_failure;

static bool due(uint32_t now, uint32_t when)
{
    return (int32_t)(now - when) >= 0;
}

static enum Result exchange(uint32_t now, uint8_t instruction, const uint8_t *args,
                            unsigned length, unsigned expected, MxReply *reply)
{
    if (!transaction) {
        exchange_failure = NO_EXCHANGE_FAILURE;
        uint8_t packet[MX_CAP];
        const unsigned size = mx_packet(protocol, id, instruction, args, length, packet);
        if (!size || !dxl_uart_write(packet, size)) {
            exchange_failure = TX_START_FAILURE;
            return FAILURE;
        }
        rx_size = 0;
        transaction = true;
        settling = false;
        sent_at = now;
        return WAITING;
    }
    if (instruction == 3u && dxl_uart_idle()) {
        if (!settling) {
            settling = true;
            /* Leave time for a complete optional write status packet at 9600 baud. */
            const uint32_t baud = mx_steering.baud;
            settle_at = now + WRITE_SETTLE_MS + (120000u + baud - 1u) / baud;
        }
        while (dxl_uart_read() >= 0) {}
        if (due(now, settle_at)) {
            transaction = false;
            return SUCCESS;
        }
    } else {
        for (int byte; (byte = dxl_uart_read()) >= 0;) {
            if (rx_size == sizeof(rx)) {
                for (unsigned i = 1; i < rx_size; ++i) rx[i - 1] = rx[i];
                --rx_size;
            }
            rx[rx_size++] = (uint8_t)byte;
            for (unsigned start = 0; start + 6u <= rx_size; ++start) {
                if (!mx_reply(protocol, rx + start, rx_size - start, reply) ||
                    (id != 254u && reply->id != id)) continue;
                if (reply->error || reply->size == expected) {
                    transaction = false;
                    if (reply->error) {
                        exchange_failure = MOTOR_STATUS_ERROR;
                        dxl_debug.last_motor_error = reply->error;
                        ++dxl_debug.motor_errors;
                    }
                    return reply->error ? FAILURE : SUCCESS;
                }
            }
        }
    }
    if (now - sent_at < REPLY_MS + (mx_steering.baud <= 9600u ? 15u : 0u)) return WAITING;
    dxl_uart_abort();
    transaction = false;
    ++dxl_debug.timeouts;
    exchange_failure = REPLY_TIMEOUT;
    return FAILURE;
}

static enum Result read_reg(uint32_t now, unsigned address, unsigned length, uint32_t *value)
{
    uint8_t args[4] = {(uint8_t)address, (uint8_t)length, 0, 0};
    if (protocol == 2u) {
        args[1] = (uint8_t)(address >> 8);
        args[2] = (uint8_t)length;
    }
    MxReply reply;
    const enum Result result = exchange(now, 2, args, protocol == 2u ? 4u : 2u, length, &reply);
    if (result == SUCCESS) {
        *value = 0u;
        for (unsigned i = 0; i < length; ++i) *value |= (uint32_t)reply.data[i] << (8u * i);
    }
    return result;
}

static enum Result write_reg(uint32_t now, unsigned address, unsigned length, uint32_t value)
{
    uint8_t args[6];
    unsigned size = 0;
    args[size++] = (uint8_t)address;
    if (protocol == 2u) args[size++] = (uint8_t)(address >> 8);
    for (unsigned i = 0; i < length; ++i) args[size++] = (uint8_t)(value >> (8u * i));
    MxReply unused;
    return exchange(now, 3, args, size, 0, &unused);
}

static enum Result write_checked(uint32_t now, unsigned address, unsigned length, uint32_t value)
{
    if (!verifying) {
        const enum Result result = write_reg(now, address, length, value);
        if (result == SUCCESS) verifying = true;
        return result == FAILURE ? FAILURE : WAITING;
    }
    uint32_t actual = 0;
    const enum Result result = read_reg(now, address, length, &actual);
    if (result != WAITING) verifying = false;
    return result == SUCCESS && actual != value ? FAILURE : result;
}

static void release_torque(uint32_t now, uint8_t error)
{
    if (transaction) dxl_uart_abort();
    transaction = verifying = false;
    mx_steering.valid = mx_steering.automatic = mx_steering.torque_off = false;
    mx_steering.error = error;
    phase = OFF;
    next_at = now;
}

static void advance_probe(uint32_t now)
{
    ++candidate;
    if (extended_scan && candidate == 1u) candidate = 21u;
    if (candidate == (extended_scan ? 254u : 21u)) {
        candidate = 0u;
        if (++rate_index == sizeof(rates) / sizeof(rates[0])) {
            rate_index = 0u;
            extended_scan = !extended_scan;
        }
        phase = SCAN;
        next_at = now;
    } else {
        phase = PING;
    }
}

static void discover(uint32_t now)
{
    if (phase == SCAN) {
        if (!dxl_uart_set_baud(rates[rate_index])) {
            next_at = now + RETRY_MS;
            return;
        }
        mx_steering.baud = rates[rate_index];
        next_at = now + 3u;
        phase = PING;
        return;
    }
    if (phase == PING) {
        if (!transaction) {
            protocol = candidate == 0u && !extended_scan ? 2u : 1u;
            id = protocol == 2u ? 254u : (uint8_t)candidate;
        }
        MxReply reply;
        const enum Result result = exchange(now, 1, 0, 0, protocol == 2u ? 3u : 0u, &reply);
        if (result == SUCCESS) {
            id = reply.id;
            phase = MODEL;
        } else if (result == FAILURE) advance_probe(now);
        return;
    }
    uint32_t model = 0;
    const enum Result result = read_reg(now, 0, 2, &model);
    if (result == SUCCESS && (model == 30u || (model == 29u && protocol == 1u))) {
        modern = model == 30u;
        mx_steering.model = (uint16_t)model;
        mx_steering.id = id;
        mx_steering.protocol = protocol;
        dxl_debug.seen_model = (uint16_t)model;
        dxl_debug.device_id = id;
        release_torque(now, 0);
    } else if (result != WAITING) advance_probe(now);
}

static void publish_position(uint32_t now, uint32_t raw)
{
    mx_steering.position = (uint16_t)(raw & 4095u);
    mx_steering.valid = true;
    sampled_at = now;
}

bool mx_steering_center(void)
{
    if (!mx_steering.valid || !mx_steering.torque_off) return false;
    mx_steering.center = mx_steering.position;
    mx_steering.centered = true;
    mx_steering.oriented = false;
    mx_steering.error = 0;
    return true;
}

static int position_delta(void)
{
    return ((int)mx_steering.position - (int)mx_steering.center + 6144) % 4096 - 2048;
}

bool mx_steering_right(void)
{
    if (!mx_steering.valid || !mx_steering.centered || !mx_steering.torque_off) return false;
    const int delta = position_delta();
    if (delta > MANUAL_SPAN || delta < -MANUAL_SPAN || (delta > -64 && delta < 64)) return false;
    steering_direction = delta < 0 ? -1 : 1;
    mx_steering.oriented = true;
    return true;
}

int16_t mx_steering_input(void)
{
    if (!mx_steering.valid || !mx_steering.centered || !mx_steering.oriented) return 0;
    int delta = steering_direction * position_delta();
    if (delta >= -DEADZONE && delta <= DEADZONE) return 0;
    const int span = mx_steering.automatic ? AUTO_SPAN : MANUAL_SPAN;
    if (delta > span) delta = span;
    if (delta < -span) delta = -span;
    return (int16_t)(delta * 1000 / span);
}

static void manual_service(uint32_t now, bool automatic)
{
    const unsigned torque = modern ? 64u : 24u;
    uint32_t value = 0;
    enum Result result;
    if (phase == OFF) {
        result = write_checked(now, torque, 1, 0);
        if (result == SUCCESS) {
            mx_steering.torque_off = true;
            if (mx_steering.error != 3u) mx_steering.error = 0;
            phase = watchdog_owned ? WATCHDOG_OFF : MANUAL_POSITION;
        } else if (result == FAILURE) {
            mx_steering.error = 6;
            next_at = now + RETRY_MS;
        }
    } else if (phase == WATCHDOG_OFF) {
        result = write_checked(now, 98, 1, 0);
        if (result == SUCCESS) {
            watchdog_owned = false;
            phase = MANUAL_POSITION;
        } else if (result == FAILURE) next_at = now + RETRY_MS;
    } else if (phase == MANUAL_TORQUE) {
        result = read_reg(now, torque, 1, &value);
        if (result == SUCCESS && value == 0u) phase = MANUAL_POSITION;
        else if (result != WAITING) release_torque(now, 6);
    } else {
        result = read_reg(now, modern ? 132u : 36u, modern ? 4u : 2u, &value);
        if (result == SUCCESS) {
            publish_position(now, value);
            if (automatic && mx_steering.centered && mx_steering.oriented && !auto_fault) {
                step = 0;
                phase = SETUP;
            } else {
                phase = MANUAL_TORQUE;
                next_at = now + SAMPLE_MS;
            }
        } else if (result == FAILURE) {
            release_torque(now, 2);
            next_at = now + RETRY_MS;
        }
    }
}

enum Check { HIGH_LIMIT, LOW_LIMIT, EXPECT, POWER_LIMIT, VOLTAGE, TEMPERATURE, HOLD,
             SET, LIMITED_POWER, GOAL, WATCHDOG, ENABLE, CONFIRM };
typedef struct { enum Check check; uint8_t address, length; uint32_t value; } SetupStep;
static const SetupStep legacy_steps[] = {
    {HIGH_LIMIT,8,2,0}, {LOW_LIMIT,6,2,0}, {POWER_LIMIT,14,2,0},
    {VOLTAGE,42,1,0}, {TEMPERATURE,43,1,0}, {HOLD,36,2,0},
    {SET,32,2,20}, {LIMITED_POWER,34,2,128}, {GOAL,30,2,0},
    {ENABLE,24,1,1}, {CONFIRM,36,2,0}
};
static const SetupStep modern_steps[] = {
    {HIGH_LIMIT,48,4,0}, {LOW_LIMIT,52,4,0}, {EXPECT,11,1,3},
    {EXPECT,10,1,0}, {EXPECT,20,4,0}, {EXPECT,70,1,0}, {EXPECT,98,1,0},
    {POWER_LIMIT,36,2,0}, {VOLTAGE,144,2,0}, {TEMPERATURE,146,1,0},
    {HOLD,132,4,0}, {SET,112,4,10}, {SET,108,4,5}, {LIMITED_POWER,100,2,100},
    {GOAL,116,4,0}, {WATCHDOG,98,1,15}, {ENABLE,64,1,1}, {CONFIRM,132,4,0}
};

static enum Result setup_step(uint32_t now, const SetupStep *item)
{
    uint32_t value = 0;
    switch (item->check) {
    case SET:
        return write_checked(now, item->address, item->length, item->value);
    case LIMITED_POWER:
        return write_checked(now, item->address, item->length, limit < item->value ? limit : item->value);
    case GOAL:
        return write_checked(now, item->address, item->length, hold);
    case ENABLE:
        mx_steering.valid = mx_steering.torque_off = false;
        return write_checked(now, item->address, item->length, item->value);
    case WATCHDOG:
        watchdog_owned = true;
        return write_checked(now, item->address, item->length, item->value);
    default:
        break;
    }
    const enum Result result = read_reg(now, item->address, item->length, &value);
    if (result != SUCCESS) return result;
    const uint32_t center = mx_steering.center;
    switch (item->check) {
    case HIGH_LIMIT:
        upper = value;
        return upper <= 4095u ? SUCCESS : FAILURE;
    case LOW_LIMIT:
        lower = value;
        return lower < upper && center >= lower + AUTO_SPAN && center + AUTO_SPAN <= upper ? SUCCESS : FAILURE;
    case EXPECT: return value == item->value ? SUCCESS : FAILURE;
    case POWER_LIMIT: limit = value; return limit != 0u ? SUCCESS : FAILURE;
    case VOLTAGE: return value >= 100u && value <= 148u ? SUCCESS : FAILURE;
    case TEMPERATURE: return value < 60u ? SUCCESS : FAILURE;
    case HOLD:
        hold = value;
        return hold >= center - AUTO_SPAN && hold <= center + AUTO_SPAN ? SUCCESS : FAILURE;
    case CONFIRM:
        if (value < lower || value > upper || value + 32u < hold || value > hold + 32u)
            return FAILURE;
        publish_position(now, value);
        mx_steering.automatic = true;
        mx_steering.error = 0;
        return SUCCESS;
    default: return FAILURE;
    }
}

static void automatic_service(uint32_t now, int16_t goal)
{
    enum Result result;
    uint32_t value = 0;
    const unsigned size = modern ? 4u : 2u;
    if (phase == SETUP) {
        const SetupStep *const settings = modern ? modern_steps : legacy_steps;
        const unsigned count = modern ? sizeof(modern_steps)/sizeof(modern_steps[0])
                                      : sizeof(legacy_steps)/sizeof(legacy_steps[0]);
        result = setup_step(now, &settings[step]);
        if (result == SUCCESS && ++step == count) phase = TRACK;
    } else if (phase == TRACK) {
        if (!transaction) {
            const int limited = goal < -1000 ? -1000 : goal > 1000 ? 1000 : goal;
            target = (uint32_t)((int)mx_steering.center + steering_direction * limited * AUTO_SPAN / 1000);
        }
        result = write_reg(now, modern ? 116u : 30u, size, target);
        if (result == SUCCESS) {
            mx_steering.target = (uint16_t)target;
            phase = TRACK_POSITION;
        }
    } else if (phase == TRACK_POSITION) {
        result = read_reg(now, modern ? 132u : 36u, size, &value);
        if (result == SUCCESS) {
            const int32_t delta = value <= upper ? (int32_t)value - mx_steering.center : INT32_MAX;
            if (value < lower || delta < -AUTO_SPAN - 32 || delta > AUTO_SPAN + 32) result = FAILURE;
            else {
                publish_position(now, value);
                phase = TRACK_TORQUE;
            }
        }
    } else {
        result = read_reg(now, modern ? 64u : 24u, 1, &value);
        if (result == SUCCESS && value == 1u) {
            phase = TRACK;
            next_at = now + SAMPLE_MS;
        } else if (result == SUCCESS) result = FAILURE;
    }
    if (result == FAILURE) {
        mx_auto_failure.phase = phase;
        mx_auto_failure.exchange_failure = exchange_failure;
        mx_auto_failure.setup_step = step;
        mx_auto_failure.at_ms = now;
        mx_auto_failure.reported_value = value;
        mx_auto_failure.target = target;
        mx_auto_failure.overrun_errors = dxl_debug.overrun_errors;
        mx_auto_failure.timeouts = dxl_debug.timeouts;
        mx_auto_failure.motor_status = exchange_failure == MOTOR_STATUS_ERROR ? dxl_debug.last_motor_error : 0;
        auto_fault = true;
        release_torque(now, 3);
    }
}

void mx_steering_service(uint32_t now, bool automatic, int16_t goal)
{
    dxl_uart_poll();
    if (!automatic) auto_fault = false;
    if (phase >= SETUP && !automatic) release_torque(now, 0);
    if (mx_steering.valid && now - sampled_at >= 250u) mx_steering.valid = false;
    if (!due(now, next_at)) return;
    if (phase < OFF) discover(now);
    else if (phase < SETUP) manual_service(now, automatic);
    else automatic_service(now, goal);
}

bool mx_steering_bus_busy(void)
{
    return transaction;
}
