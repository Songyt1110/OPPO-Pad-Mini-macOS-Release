// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C: the decoder device of the video core (qcom_iris/kernel/IrisMedia.cpp over src/IrisSession.c, both the driver's own sources)
// played by a small firmware, through a change of the picture size inside a stream. What the client must see is the "Dynamic
// Resolution Change" of V4L2's stateful decoder interface (kernel documentation, dev-decoder); what the firmware must be sent is
// the order of mainline's iris driver (iris_vb2.c, iris_vdec.c: iris_process_streamon_output).
#undef NDEBUG
#include <assert.h>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdio.h>
#include <string.h>
#include <vector>
#include <IOKit/IOMemoryDescriptor.h>
#include "IrisMedia.h"
#include "QcomIrisDevice.h"
extern "C" {
#include "QcomIrisHfi.h"
#include "QcomIrisSession.h"
}

// --- The firmware ----------------------------------------------------------------------------------------------------------------
namespace {
constexpr uint32_t StreamonCapture = 9, StreamonOutput = 10;   // V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, _OUTPUT_MPLANE
struct Command { uint32_t type, port, value; };
IOLock gLock;
qcom_iris_core gCore;
qcom_iris_session *gSession;
std::vector<Command> gCommands;              // commands, no buffers and no properties
std::deque<qcom_iris_hfi_buffer> gPictures;  // the picture buffers the firmware holds
bool gStopRaw;                               // a STOP of the picture side to answer
unsigned gGivenBack;

void deliver(uint32_t type, uint32_t port, uint32_t payloadInfo, const void *payload, uint32_t size) {
    alignas(8) uint8_t message[256];
    qcom_iris_hfi_writer w;
    qcom_iris_hfi_begin(&w, message, sizeof message, gSession->session_id, 1);
    qcom_iris_hfi_add(&w, type, HFI_FW_FLAGS_SUCCESS, payloadInfo, port, 1, payload, size);
    assert(w.ok);
    qcom_iris_session_handle(gSession, message);
}
void giveBack(uint32_t bytes, uint64_t timestamp, uint32_t flags) {
    assert(!gPictures.empty());
    qcom_iris_hfi_buffer b = gPictures.front();
    gPictures.pop_front();
    b.data_size = bytes; b.timestamp = timestamp; b.flags = flags;
    deliver(HFI_CMD_BUFFER, HFI_PORT_RAW, HFI_PAYLOAD_STRUCTURE, &b, sizeof b);
}
void picture(uint64_t timestamp) { IOLockLock(&gLock); giveBack(1000, timestamp, 0); IOLockUnlock(&gLock); }
void last(uint32_t flag) { IOLockLock(&gLock); giveBack(0, 0, flag); IOLockUnlock(&gLock); }
void info(uint32_t type) { IOLockLock(&gLock); deliver(type, HFI_PORT_RAW, HFI_PAYLOAD_NONE, nullptr, 0); IOLockUnlock(&gLock); }
// The stream's new size: `right`, `bottom` cut from the coded picture.
void settings(uint32_t width, uint32_t height, uint32_t right = 0, uint32_t bottom = 0) {
    alignas(8) uint8_t message[512];
    qcom_iris_hfi_writer w;
    IOLockLock(&gLock);
    const uint32_t resolution = width << 16 | height, crop[2] = {0, right << 16 | bottom}, depth = 8u << 16 | 8u, count = 6;
    qcom_iris_hfi_begin(&w, message, sizeof message, gSession->session_id, 1);
    qcom_iris_hfi_add(&w, HFI_PROP_BITSTREAM_RESOLUTION, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 1, &resolution, 4);
    qcom_iris_hfi_add(&w, HFI_PROP_CROP_OFFSETS, 0, HFI_PAYLOAD_64_PACKED, HFI_PORT_BITSTREAM, 2, crop, 8);
    qcom_iris_hfi_add(&w, HFI_PROP_LUMA_CHROMA_BIT_DEPTH, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 3, &depth, 4);
    qcom_iris_hfi_add(&w, HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 4, &count, 4);
    qcom_iris_hfi_add(&w, HFI_CMD_SETTINGS_CHANGE, HFI_FW_FLAGS_SUCCESS, HFI_PAYLOAD_NONE, HFI_PORT_BITSTREAM, 5, nullptr, 0);
    assert(w.ok);
    qcom_iris_session_handle(gSession, message);
    IOLockUnlock(&gLock);
}
}  // namespace

// --- The board (QcomIrisDevice.h) and the core, as far as the decoder device calls them ---------------------------------------------
bool QcomIrisDeviceReady(void) { return true; }
IOLock *QcomIrisDeviceLock(void) { return &gLock; }
qcom_iris_core *QcomIrisDeviceCore(void) { return &gCore; }
int QcomIrisDeviceMap(IOMemoryDescriptor *memory, uint64_t offset, uint64_t length, QcomIrisBuffer *b) {
    static uint32_t next = 0x10000000;
    assert(memory->getLength() >= offset + length);
    *b = {memory, next, offset, length, nullptr, nullptr};
    next += uint32_t(length + 4095) & ~4095u;
    return 0;
}
void QcomIrisDeviceRelease(QcomIrisBuffer *b) { *b = {}; }
int QcomIrisDeviceAllocateInternal(uint32_t, uint64_t *address, void **handle) {
    static uint32_t next = 0x80000000;
    *address = next; *handle = new char; next += 4096;
    return 0;
}
void QcomIrisDeviceReleaseInternal(void *handle) { delete static_cast<char *>(handle); }
int QcomIrisDeviceSend(const void *message, uint32_t) {
    for (const qcom_iris_hfi_packet *p = qcom_iris_hfi_next(message, nullptr); p; p = qcom_iris_hfi_next(message, p)) {
        if (p->type <= HFI_CMD_BEGIN || p->type >= HFI_CMD_END) continue;
        if (p->type == HFI_CMD_BUFFER) {
            qcom_iris_hfi_buffer b;
            memcpy(&b, p->payload, sizeof b);
            if (b.type == HFI_BUFFER_RAW) gPictures.push_back(b);
            continue;
        }
        gCommands.push_back({p->type, p->port, p->size > sizeof *p ? p->payload[0] : 0});
        if (p->type == HFI_CMD_STOP && p->port == HFI_PORT_RAW) gStopRaw = true;
    }
    return 0;
}
// The firmware answers while the driver waits: at a STOP every picture buffer comes back empty first.
bool QcomIrisDeviceWait(qcom_iris_session *s, unsigned) {
    if (gStopRaw) {
        gStopRaw = false;
        while (!gPictures.empty()) { giveBack(0, 0, 0); ++gGivenBack; }
        deliver(HFI_CMD_STOP, HFI_PORT_RAW, HFI_PAYLOAD_NONE, nullptr, 0);
    }
    s->responded = true;
    return true;
}
void QcomIrisDeviceSignal(qcom_iris_session *) {}
extern "C" {
int qcom_iris_core_get(qcom_iris_core *) { return 0; }
void qcom_iris_core_put(qcom_iris_core *) {}
int qcom_iris_core_init(qcom_iris_core *c) { c->state = QcomIrisCoreInit; return 0; }
uint32_t qcom_iris_core_session_id(qcom_iris_core *c) { return ++c->next_session_id; }
int qcom_iris_core_add_session(qcom_iris_core *, qcom_iris_session *s) { gSession = s; return 0; }
void qcom_iris_core_remove_session(qcom_iris_core *, qcom_iris_session *) { gSession = nullptr; }
}

// --- The client --------------------------------------------------------------------------------------------------------------------
namespace {
enum : uint32_t { GFmt = 4, SFmt = 5, Reqbufs = 8, Querybuf = 9, Streamon = 18, Streamoff = 19, GSelection = 94, DecoderCmd = 96 };
enum : uint32_t { Error = 0x40, Last = 0x100000, Eos = 2, SourceChange = 5 };
struct Event { uint32_t kind, type, index, bytes, flags; int64_t timestamp; };   // kind 1 a dequeued buffer, 2 an event
struct Buffer { uint32_t index, type, words[20]; uint32_t bytesused, length, rest[14]; };   // v4l2_buffer and one v4l2_plane
static_assert(sizeof(Buffer) == 88 + 64);
std::mutex gEventLock;
std::condition_variable gEventCome;
std::deque<Event> gEvents;
uint32_t gOpen;   // the session whose events are wanted: a closed one's go nowhere, as in VtHost.cpp's mediaSink

void sink(void *, const uint8_t *bytes, uint32_t size) {
    Event e = {};
    memcpy(&e.kind, bytes, 4);
    if (e.kind == 1) {
        Buffer b;
        assert(size == 8 + sizeof b);
        memcpy(&b, bytes + 8, sizeof b);
        e.type = b.type; e.index = b.index; e.bytes = b.bytesused; e.flags = b.words[1];
        memcpy(&e.timestamp, bytes + 8 + 24, 8);
    } else if (e.kind == 2) {
        memcpy(&e.type, bytes + 8, 4);
    }
    uint32_t session;
    memcpy(&session, bytes + 4, 4);
    std::lock_guard<std::mutex> hold(gEventLock);
    if (session != gOpen) return;
    gEvents.push_back(e);
    gEventCome.notify_all();
}
Event next() {
    std::unique_lock<std::mutex> hold(gEventLock);
    assert(gEventCome.wait_for(hold, std::chrono::seconds(5), [] { return !gEvents.empty(); }));
    const Event e = gEvents.front();
    gEvents.pop_front();
    return e;
}
void expectEvent(uint32_t type) {
    const Event e = next();
    assert(e.kind == 2 && e.type == type);
}
uint32_t expectPicture(int64_t timestamp) {
    const Event e = next();
    assert(e.kind == 1 && e.type == StreamonCapture && e.bytes == 1000 && e.timestamp == timestamp && !(e.flags & (Error | Last)));
    return e.index;
}
void expectLast() {
    const Event e = next();
    assert(e.kind == 1 && e.type == StreamonCapture && !e.bytes && (e.flags & Last) && !(e.flags & Error));
}

struct Decoder {
    uint32_t id = 0;
    std::vector<IOMemoryDescriptor *> memory;
    uint32_t length = 0;

    int call(uint32_t code, void *payload, uint32_t size) { return iris_media_ioctl(IrisMediaDecoder, id, code, payload, size, size); }
    int call(uint32_t code, uint32_t type) { return call(code, &type, 4); }
    int request(uint32_t type, uint32_t &count) {
        uint32_t r[5] = {count, type, 2 /* USERPTR */, 0, 0};
        const int e = call(Reqbufs, r, sizeof r);
        count = r[0];
        return e;
    }
    void open(uint32_t fourcc, uint32_t width, uint32_t height) {
        gCommands.clear(); gPictures.clear(); gGivenBack = 0;
        assert(!iris_media_open(IrisMediaDecoder, &id));
        { std::lock_guard<std::mutex> hold(gEventLock); gOpen = id; }
        uint32_t f[52] = {StreamonOutput, 0, width, height, fourcc};
        assert(!call(SFmt, f, sizeof f));
        uint32_t count = 4;
        assert(!request(StreamonOutput, count) && count == 4);
        assert(!call(Streamon, StreamonOutput));
    }
    // The capture setup of the interface: G_FMT, the visible rectangle, REQBUFS, QUERYBUF, QBUF, STREAMON.
    void capture(uint32_t stride, uint32_t rows, uint32_t width, uint32_t height) {
        uint32_t f[52] = {StreamonCapture};
        assert(!call(GFmt, f, sizeof f) && f[2] == stride && f[3] == rows);
        uint32_t s[16] = {1 /* V4L2_BUF_TYPE_VIDEO_CAPTURE */, 0x100 /* V4L2_SEL_TGT_COMPOSE */};
        assert(!call(GSelection, s, sizeof s) && !s[3] && !s[4] && s[5] == width && s[6] == height);
        uint32_t count = 6;
        assert(!request(StreamonCapture, count) && count >= 6);
        Buffer b = {};
        b.type = StreamonCapture;
        assert(!call(Querybuf, &b, sizeof b));
        length = b.length;
        assert(length >= stride * rows * 3 / 2);
        for (uint32_t i = 0; i < 6; ++i) { memory.push_back(new IOMemoryDescriptor(length)); assert(!queue(i)); }
        assert(!call(Streamon, StreamonCapture));
        assert(gPictures.size() == 6);
        for (const auto &p : gPictures) assert(p.buffer_size == length);
    }
    int queue(uint32_t index) {
        Buffer b = {};
        b.index = index; b.type = StreamonCapture; b.words[13] = 2; b.length = length;
        return iris_media_qbuf(IrisMediaDecoder, id, &b, memory[index]);
    }
    void release() {
        uint32_t none = 0;
        assert(!call(Streamoff, StreamonCapture) && !request(StreamonCapture, none));
        for (IOMemoryDescriptor *m : memory) delete m;
        memory.clear();
    }
    void close() {
        { std::lock_guard<std::mutex> hold(gEventLock); assert(gEvents.empty()); gOpen = 0; }
        assert(!iris_media_close(IrisMediaDecoder, id));
        for (IOMemoryDescriptor *m : memory) delete m;
        memory.clear();
    }
};

unsigned at(uint32_t type, uint32_t port, unsigned from) {
    for (unsigned i = from; i < gCommands.size(); ++i) if (gCommands[i].type == type && gCommands[i].port == port) return i;
    return ~0u;
}

// Pictures of one size, a change to another inside the stream, pictures of that one.
void change(uint32_t fourcc, uint32_t w, uint32_t h, uint32_t stride, uint32_t rows, uint32_t w2, uint32_t h2, uint32_t coded2, uint32_t stride2,
            uint32_t rows2) {
    Decoder d;
    d.open(fourcc, w, h);
    settings(w, h);
    expectEvent(SourceChange);
    d.capture(stride, rows, w, h);
    const uint32_t before = d.length;
    picture(1);
    assert(!d.queue(expectPicture(1)));

    settings(coded2, h2, coded2 - w2);
    expectEvent(SourceChange);
    // The pictures from before are still to come: their buffers go on in the size they were asked for with.
    for (int64_t t = 2; t < 12; ++t) {
        picture(t);
        assert(!d.queue(expectPicture(t)));
        assert(gPictures.back().buffer_size == before);
    }
    last(HFI_BUF_FW_FLAG_PSC_LAST);
    expectLast();                    // and no EOS: the stream goes on
    const unsigned from = unsigned(gCommands.size());
    d.release();
    assert(gGivenBack == 5 && gPictures.empty());
    d.capture(stride2, rows2, w2, h2);
    const unsigned stop = at(HFI_CMD_STOP, HFI_PORT_RAW, from), resume = at(HFI_CMD_RESUME, HFI_PORT_BITSTREAM, from),
                   start = at(HFI_CMD_START, HFI_PORT_RAW, from);
    assert(stop < resume && resume < start && start != ~0u);
    assert(gCommands[resume].value == HFI_CMD_SETTINGS_CHANGE);
    assert(gSession->src_width == coded2 && gSession->src_height == h2 && gSession->state == QcomIrisStreaming && !gSession->sub_state);
    // Nothing in between: what the stop gave back is no picture.
    picture(20);
    assert(!d.queue(expectPicture(20)));
    d.close();
}

// A drain asked for while the change is under way ends behind it.
void drainAcross() {
    Decoder d;
    d.open(0x30395056 /* VP90 */, 1920, 1080);
    settings(1920, 1080);
    expectEvent(SourceChange);
    d.capture(1920, 1088, 1920, 1080);
    uint32_t stop[18] = {1};
    assert(!d.call(DecoderCmd, stop, sizeof stop));
    settings(1280, 720);
    expectEvent(SourceChange);
    last(HFI_BUF_FW_FLAG_PSC_LAST);
    expectLast();
    d.release();
    d.capture(1280, 736, 1280, 720);
    picture(7);
    expectPicture(7);
    last(HFI_BUF_FW_FLAG_LAST);
    expectLast();
    expectEvent(Eos);
    d.close();
}

// No buffer there for the flag: the firmware's information packet says it.
void lastWithoutBuffer() {
    Decoder d;
    d.open(0x30395056, 1920, 1080);
    settings(1920, 1080);
    expectEvent(SourceChange);
    d.capture(1920, 1088, 1920, 1080);
    for (int64_t t = 1; t <= 6; ++t) { picture(t); expectPicture(t); }
    settings(1280, 720);
    expectEvent(SourceChange);
    info(HFI_INFO_HFI_FLAG_PSC_LAST);
    expectEvent(Eos);
    d.release();
    d.capture(1280, 736, 1280, 720);
    picture(9);
    assert(!d.queue(expectPicture(9)));
    uint32_t stop[18] = {1};
    assert(!d.call(DecoderCmd, stop, sizeof stop));
    info(HFI_INFO_HFI_FLAG_DRAIN_LAST);
    expectEvent(Eos);
    d.close();
}
}  // namespace

int main() {
    gCore.num_vpp_pipe = 1;
    iris_media_set_sink(IrisMediaDecoder, sink, nullptr);
    change(0x30395056 /* VP90 */, 1920, 1080, 1920, 1088, 854, 480, 856, 896, 480);
    change(0x30395056, 854, 480, 896, 480, 1920, 1080, 1920, 1920, 1088);
    change(0x31305641 /* AV01 */, 1920, 1080, 1920, 1088, 854, 480, 856, 896, 480);
    drainAcross();
    lastWithoutBuffer();
    puts("iris_media_host_test: PASS");
}
