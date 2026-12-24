"""The message services no ROM code calls, on CDB104 and CDB105: send and wait (TRAPA 0x20) with
reply (TRAPA 0x29), post and raise (TRAPA 0x22), the lock attempt (TRAPA 0x26) and TRAPA 0x2c.

- The services are called by task code the test puts in the buffer RAM. A task reaches its code
  through the disc extension's word for it, which the dispatch of a task with a message jumps
  through. A case gives each task its blocks, one for each message the task is dispatched with: a
  block points the task's word at the next block, then calls its services in order.
- Every case starts from reset run to the idle loop and sends command 05, which wakes task 6 into
  its first block. From idle on a run is allowed the messages layer's code and writes.
- After each call the task code passes a mark. At each mark the test keeps the current task, r0 and
  r11 to r13, and the on-chip RAM, and compares them with a model of the services: the task
  records, the mailboxes, the ready chains and the current pointer. A mark may be where the test
  sends command 05 again, so IRQ6 interrupts the task there.
- A case ends at the idle loop, at the dispatch's diagnostic for a message that is not the task's,
  or in the CPU's address error: two cases have send walk a ready chain into a longword at an odd
  address.
- Pinned: where each case ends, its instructions from idle, the exceptions it enters, the
  interrupts accepted, the marks passed and the walk's addresses, and the area's instructions the
  cases reach.
"""
from collections import namedtuple

from cdblock import binding, host
from cdblock.host import RunError

from . import areas
from .bench import IDLE, IRQ6, Bench, Failure, require
from .checks import STOPS as SETUP_STOPS
from .checks import TASK_CODE, TASK_WORDS
from .common import EmulatorError, Suite
from .pins import Pins
from .state import CURRENT, idle_board, poke32, record

# Task 6's message dispatch, beside the setup's stops less task 8's entry and the reply's resume.
STOPS = (set(SETUP_STOPS) - {0xA010, 0x116C}) | {IDLE, 0x2798}
MESSAGES = areas.ranges("messages")
CODE, CODE_END = TASK_CODE
WORDS = TASK_WORDS[0]
# Send's walk of a ready chain, where r0 holds the address it reads next, and the dispatch's
# diagnostic for a message whose destination is another task.
WALK, MISMATCH = 0x0F16, 0x1164
ADDRESS_ERROR = 9

# A call a block makes, what the model expects at a mark and what the test keeps there.
Op = namedtuple("Op", "kind r11 r12 r13 r0")
Regs = namedtuple("Regs", "r0 r11 r12 r13", defaults=(None, None, None, None))
Expect = namedtuple("Expect", "pc task r0 r11 r12 r13 ram")


def send(m, a=0x5E5E0012, b=0x5E5E0013):
    return Op("send", m, a, b, 0)


def post(m):
    return Op("post", m, 0, 0, 0)


def raise_(m):
    return Op("raise", m, 0, 0, 0)


def wait():
    return Op("wait", 0, 0, 0, 0)


def reply(a, b):
    return Op("reply", 0, a, b, 0)


def attempt(m):
    return Op("try", m, 0, 0, 0)


def release(m):
    return Op("release", m, 0, 0, 0)


def trap2c(r0, r11):
    return Op("trap2c", r11, 0, 0, r0)


def irq():
    """A mark where the test sends command 05."""
    return Op("irq", 0, 0, 0, 0)


TRAPA = {"send": 0xC320, "post": 0xC321, "raise": 0xC322, "wait": 0xC323, "reply": 0xC329, "try": 0xC326,
         "release": 0xC327, "trap2c": 0xC32C}


class Writer:
    """SH-1 task code. Each longword a register is loaded with is a literal after the code."""

    def __init__(self, base):
        self.base, self.words, self.loads = base, [], []

    def here(self):
        return self.base + 2 * len(self.words)

    def load(self, r, v):
        """MOV.L @(disp,PC),Rn, its displacement set once the literals have their places."""
        self.loads.append((len(self.words), v))
        self.words.append(0xD000 | r << 8)

    def emit(self, w):
        self.words.append(w)

    def mark(self):
        """A NOP the run stops at."""
        a = self.here()
        self.emit(0x0009)
        return a

    def end(self):
        return ((self.here() + 3) & ~3) + 4 * len(self.loads)

    def place(self, bd):
        pool = (self.here() + 3) & ~3
        for k, (index, _) in enumerate(self.loads):
            pc = self.base + 2 * index
            disp = (pool + 4 * k - ((pc & ~3) + 4)) // 4
            require(0 <= disp < 256, "a literal within its load's reach")
            self.words[index] |= disp
        bd.poke(self.base, b"".join(w.to_bytes(2, "big") for w in self.words))
        if pool > self.here():
            bd.poke(self.here(), b"\x00\x09")
        for k, (_, value) in enumerate(self.loads):
            poke32(bd, pool + 4 * k, value)


class Layout:
    """Where the task code's marks are: the address of each by task, block and call, and back, the
    marks where command 05 is sent and those past a task's last block."""

    def __init__(self):
        self.address, self.place, self.irq, self.unexpected = {}, {}, set(), set()


def build(bd, programs):
    """Writes each task's blocks and points its word at the first. Two passes: the first finds
    where each block starts, the second writes each block's store of the next one's address."""
    out, base = Layout(), CODE
    for ident, blocks in programs:
        starts = [0] * (len(blocks) + 1)
        for second in (False, True):
            w = Writer(base)
            for b, block in enumerate(blocks):
                starts[b] = w.here()
                entry = w.mark()
                # The task's word set to the next block: MOV.L R2,@R1.
                w.load(1, WORDS + 4 * ident)
                w.load(2, starts[b + 1])
                w.emit(0x2122)
                if second:
                    out.address[(ident, b, -1)] = entry
                    out.place[entry] = (ident, b, -1)
                for i, o in enumerate(block):
                    if o.kind == "send":
                        w.load(11, o.r11)
                        w.load(12, o.r12)
                        w.load(13, o.r13)
                    elif o.kind in ("post", "raise", "try", "release"):
                        w.load(11, o.r11)
                    elif o.kind == "reply":
                        w.load(12, o.r12)
                        w.load(13, o.r13)
                    elif o.kind == "trap2c":
                        w.load(0, o.r0)
                        w.load(11, o.r11)
                    if o.kind != "irq":
                        w.emit(TRAPA[o.kind])
                    m = w.mark()
                    if second:
                        out.address[(ident, b, i)] = m
                        out.place[m] = (ident, b, i)
                        if o.kind == "irq":
                            out.irq.add(m)
            # A dispatch with no block left: a mark that ends the case, then a branch to itself.
            starts[len(blocks)] = w.here()
            past = w.mark()
            w.emit(0xAFFE)
            w.emit(0x0009)
            if second:
                out.unexpected.add(past)
                w.place(bd)
                poke32(bd, WORDS + 4 * ident, starts[0])
                base = (w.end() + 0x1F) & ~0x1F
    require(base <= CODE_END, "the task code within its area")
    return out


def sext8(v):
    return v - 256 if v & 0x80 else v


class Model:
    """The services as the firmware documentation's kernel guide gives them, on a copy of the on-chip
    RAM, with the ROM's tables read from the dump: the records at 0x1464, the mailboxes at 0x1428
    and 0x14a0, and the ready chains at 0x13ec. The source filter is as the firmware applies it: a
    filter of 0, and a class equal to the destination's own ID, let a message through."""

    def __init__(self, rom, programs, lay, ram):
        self.rom, self.programs, self.layout, self.m = rom, dict(programs), lay, bytearray(ram)
        self.out, self.walk, self.end = [], [], "idle"
        self.next_block, self.resume, self.preempted = {}, {}, {}

    def romlong(self, a):
        return int.from_bytes(self.rom[a:a + 4], "big")

    def rl(self, a):
        require(a & 3 == 0, "the model reads a longword at an aligned address")
        if a < 0x10000:
            return self.romlong(a)
        require(0x0F000000 <= a < 0x0F001000, f"the model reads the on-chip RAM, not {a:08x}")
        a -= 0x0F000000
        return int.from_bytes(self.m[a:a + 4], "big")

    def wl(self, a, v):
        require(0x0F000000 <= a < 0x0F001000, f"the model writes the on-chip RAM, not {a:08x}")
        a -= 0x0F000000
        self.m[a:a + 4] = (v & 0xFFFFFFFF).to_bytes(4, "big")

    def rb(self, a):
        require(0x0F000000 <= a < 0x0F001000, f"the model reads the on-chip RAM, not {a:08x}")
        return self.m[a - 0x0F000000]

    def wb(self, a, v):
        require(0x0F000000 <= a < 0x0F001000, f"the model writes the on-chip RAM, not {a:08x}")
        self.m[a - 0x0F000000] = v & 0xFF

    def rec(self, ident):
        return self.romlong(0x1464 + 4 * ident)

    def emit(self, task, block, op, regs):
        a = self.layout.address.get((task, block, op))
        require(a is not None, f"a mark for task {task}, block {block}, call {op}")
        self.out.append(Expect(a, task, *regs, bytes(self.m)))

    def append(self, head, r):
        a = head
        while self.rl(a):
            a = self.rl(a) + 16
        self.wl(a, r)

    def deliver(self, msg):
        """The message stored in the destination's slot for its class: 0, or -1 where the task's
        filter or the class turns it away."""
        dest, cls = msg >> 24, msg >> 16 & 255
        r = self.rec(dest)
        flt = self.rb(r + 3)
        if not cls & 0x80 and flt and flt != cls and self.rb(r) != cls:
            return -1
        slot = self.rl(self.romlong(0x14A0 + 4 * dest) + ((cls & 0x7F) * 4 + 56 if cls & 0x80 else cls * 4))
        if not slot:
            return -1
        if not self.rl(slot):
            self.wb(r + 7, self.rb(r + 7) + 1)
        self.wl(slot, msg)
        return 0

    def post_and_ready(self, msg):
        if self.deliver(msg):
            return 0xFFFFFFFF
        dest = msg >> 24
        r = self.rec(dest)
        if self.rb(r + 1) != 1:
            return self.rb(r + 1)
        if self.rb(r + 6):
            return sext8(self.rb(r + 6)) & 0xFFFFFFFF
        self.wb(r + 6, dest * 4)
        self.append(self.romlong(0x13EC + dest * 4), r)
        return 0

    def select(self):
        for h in range(0x0F0001D8, 0x0F000208, 4):
            r = self.rl(h)
            if r:
                self.wl(h, self.rl(r + 16))
                self.wl(r + 16, 0)
                return r
        raise Failure("the model finds no task ready")

    def dispatch(self, r):
        """The dispatch of a record and the resume its state leads to. False where the case ends
        here."""
        old = sext8(self.rb(r + 1))
        self.wb(r + 1, 5)
        self.wb(r + 6, 0)
        self.wl(CURRENT, r)
        ident = self.rb(r)
        if old == 1:
            a = self.romlong(0x1428 + 4 * ident)
            while not self.rl(a):
                a += 4
            msg = self.rl(a)
            if msg >> 24 != ident:
                self.end = "mismatch"
                return False
            self.wb(r + 4, msg >> 16)
            self.wb(r + 7, self.rb(r + 7) - 1)
            self.wl(a, 0)
            b = self.next_block.get(ident, 0)
            self.next_block[ident] = b + 1
            if b >= len(self.programs[ident]):
                self.end = "past"
                return False
            regs = Regs(None, msg, None, 0)
            self.emit(ident, b, -1, regs)
            return self.run(ident, b, 0, regs)
        if old == 4 and ident == 14:
            self.end = "idle"
            return False
        require(ident in self.resume, f"a place for task {ident} to resume from state {old}")
        b, i = self.resume[ident]
        if old == 4:
            regs = self.preempted[ident]
        elif old == 2:
            regs = Regs(0, None, self.rl(r + 24), self.rl(r + 28))
            self.wl(r + 24, 0)
            self.wl(r + 28, 0)
        else:
            regs = Regs()
        self.emit(ident, b, i - 1, regs)
        return self.run(ident, b, i, regs)

    def run(self, ident, b, i, regs):
        """Task ident's block b from call i, until the task gives way and another is dispatched."""
        block = self.programs[ident][b]
        while i < len(block):
            o, me = block[i], self.rec(ident)
            self.resume[ident] = (b, i + 1)
            if o.kind == "post":
                regs = Regs(self.post_and_ready(o.r11), o.r11)
            elif o.kind == "send":
                dest, cls = o.r11 >> 24, o.r11 >> 16 & 255
                r, sender = self.rec(dest), self.rec(cls)
                if self.rb(r + 1) in (2, 3):
                    regs = Regs(0xFFFFFFFF, o.r11, o.r12, o.r13)
                else:
                    self.deliver(o.r11)
                    off = self.rb(r + 6)
                    if off:
                        a = 0x13EC + (off & 0x7F)
                        while True:
                            self.walk.append(a)
                            if a & 3:
                                self.end = "walk"
                                return False
                            r1 = self.rl(a)
                            if r1 == r:
                                self.wl(a, self.rl(r1 + 16))
                                break
                            a = r1 + 16
                    self.wb(sender + 1, 2)
                    self.wl(r + 20, sender)
                    return self.dispatch(r)
            elif o.kind == "reply":
                partner = self.rl(me + 20)
                if not partner:
                    regs = Regs(0xFFFFFFFF, None, o.r12, o.r13)
                else:
                    self.wl(partner + 24, o.r12)
                    self.wl(partner + 28, o.r13)
                    self.wb(partner + 5, self.rb(me))
                    self.wl(partner + 20, me)
                    self.wl(me + 20, 0)
                    self.wb(me + 1, 3)
                    return self.dispatch(partner)
            elif o.kind == "wait":
                if self.rb(me + 7):
                    self.wb(me + 6, ident * 4)
                    self.append(self.romlong(0x13EC + ident * 4), me)
                partner = self.rl(me + 20)
                for byte in (4, 5):
                    if partner and self.rb(me + byte) == self.rb(partner):
                        self.wb(me + byte, 0)
                        self.wl(me + 20, 0)
                        self.wb(me + 1, 1)
                        return self.dispatch(partner)
                self.wb(me + 4, 0)
                self.wb(me + 1, 1)
                return self.dispatch(self.select())
            elif o.kind == "raise":
                if self.deliver(o.r11):
                    regs = Regs(0xFFFFFFFF, o.r11)
                else:
                    dest, cls = o.r11 >> 24, o.r11 >> 16 & 255
                    r = self.rec(dest)
                    state = self.rb(r + 1)
                    if state not in (1, 4):
                        regs = Regs(state, o.r11)
                    else:
                        off = self.rb(r + 6)
                        if off:
                            a = self.romlong(0x13EC + (off & 0x7F))
                            while self.rl(a) and self.rl(a) != r:
                                a = self.rl(a) + 16
                            if self.rl(a) == r:
                                self.wl(a, self.rl(r + 16))
                                self.wl(r + 16, 0)
                        if cls & 0x80:
                            self.wb(r + 6, 0x80)
                            head, value = 0x0F0001D8, 0xFFFFFF80
                        else:
                            self.wb(r + 6, cls * 4)
                            head, value = self.romlong(0x13EC + cls * 4), cls * 4
                        self.append(head, r)
                        regs = Regs(value, o.r11)
            elif o.kind == "try":
                lock, token = self.rec(o.r11 >> 24) + 2, o.r11 >> 16 & 255
                before = self.rb(lock)
                self.wb(lock, before | 0x80)
                if not before:
                    self.wb(lock + 1, token)
                    r0 = 0
                else:
                    r0 = 0 if sext8(self.rb(lock + 1)) & 0xFFFFFFFF == token else 0xFFFFFFFF
                regs = Regs(r0, o.r11)
            elif o.kind == "release":
                lock = self.rec(o.r11 >> 24)
                require(self.rb(lock + 3) == o.r11 >> 16 & 255 and not self.rl(lock + 12),
                        "the model's release is by the owner, with no task waiting")
                self.wb(lock + 3, 0)
                self.wb(lock + 2, 0)
                regs = Regs(0, o.r11)
            elif o.kind == "trap2c":
                regs = Regs(o.r0, o.r11, regs.r12, regs.r13)
            elif o.kind == "irq":
                # The mark before the interrupt, then command 05: 06810002 posted to task 6, the
                # task requeued and the selection.
                self.emit(ident, b, i, regs)
                self.preempted[ident] = regs
                self.post_and_ready(0x06810002)
                self.wb(me + 1, 4)
                self.wb(me + 6, ident * 4)
                self.append(self.romlong(0x13EC + ident * 4), me)
                return self.dispatch(self.select())
            self.emit(ident, b, i, regs)
            i += 1
        raise Failure("the model runs past a block's last call")


def same_ram(a, b, rom, where):
    """The on-chip RAM the services keep: the records, the mailboxes, the ready chains' heads and
    the current pointer. The records' saved stack pointers are left out."""
    sp = set()
    for ident in range(1, 15):
        r = rom[0x1464 + 4 * ident + 2] << 8 | rom[0x1464 + 4 * ident + 3]
        if r:
            sp.update(range(r + 8, r + 12))
    for i in range(0x008, 0x208):
        if i not in sp and a[i] != b[i]:
            raise Failure(f"{where}: 0x0f{i:06x} holds {a[i]}, the model {b[i]}")


class MessagesBench(Bench):
    def __init__(self, image):
        super().__init__(idle_board(image), "messages", STOPS)
        self.address_error = self.bd.peek32(4 * ADDRESS_ERROR)
        self.marks, self.seen, self.walk, self.fault = set(), [], [], None

    def interrupt(self):
        """Command 05 from the host, which raises IRQ6."""
        self.command_interrupted = self.bd.cpu()
        self.irq_mark = self.bd.log_count()
        self.bd.host_command([0x0500, 0x0000, 0x8001, 0x8002])

    def execute(self, ends):
        """Runs to a stop or to one of ends, keeping what each mark shows and the walk's r0. A walk
        that reads at an odd address runs into the CPU's address error, and the case ends at its
        handler's entry."""
        bd = self.bd

        def mark(b):
            cpu = b.cpu()
            self.seen.append(Expect(cpu.pc, b.peek8(b.peek32(CURRENT)), cpu.r[0], cpu.r[11], cpu.r[12], cpu.r[13],
                                    b.peek(0x0F000000, 0x1000)))

        events = {**self.events(), **{pc: mark for pc in self.marks}, WALK: lambda b: self.walk.append(b.cpu().r[0])}
        self.exit = host.run_to(bd, self.stops | ends | {self.address_error}, events, budget=50_000_000)
        if self.exit == self.address_error:
            entered = bd.log(binding.LOG_EXCEPTION)[-1]
            self.fault = entered.text
            require(self.walk and self.walk[-1] & 3, f"an address error away from the walk: {self.fault}")
            require(entered.value == ADDRESS_ERROR and f"{self.walk[-1]:08x}" in self.fault,
                    f"the address error of the walk's read: {self.fault}")
        require(IRQ6 in self.interrupts(self.irq_mark), "IRQ6 accepted")


def cases():
    """Each case: its name, each task's blocks, how it ends, its setup and its checks, and whether
    the setup changes the idle state."""
    out = []

    def add(name, programs, end, check=None, setup=None, changed=False):
        out.append((name, programs, end, setup or (lambda b: None), check or (lambda b: None), changed))

    def rec(b, n):
        return record(b.bd, n)

    def send_reply(b):
        s = b.seen[2]
        require(s.r12 == 0x0000ABCD and s.r13 == 0xFFFF0001 and b.bd.peek32(rec(b, 6) + 24) == 0
                and b.bd.peek32(rec(b, 6) + 28) == 0, "the reply's two words in r12 and r13, cleared in the record")
    add("send-reply", [(6, [[send(0x07060005, 0x12345678, 0x9ABCDEF0), wait()]]),
                       (7, [[reply(0x0000ABCD, 0xFFFF0001), wait()]])], "idle", send_reply)

    add("send-wait", [(6, [[send(0x07060006), wait()]]), (7, [[wait()]])], "idle",
        lambda b: require(b.seen[2].r12 == 0 and b.seen[2].r13 == 0, "the sender resumed with 0 in r12 and r13"))

    add("refusals", [(6, [[send(0x07060007), send(0x07060008), wait()]]),
                     (7, [[send(0x06070003), reply(0x11, 0x22), reply(0x33, 0x44), wait()]])], "idle")

    def replier(b):
        bd = b.bd
        require(bd.peek32(rec(b, 7) + 24) == 0x0C000001 and bd.peek32(rec(b, 7) + 28) == 0x0C000002
                and bd.peek8(rec(b, 7) + 5) == 6, "the two words left in task 7's record")
    add("reply-to-replier", [(6, [[send(0x07060001), reply(0x0C000001, 0x0C000002), post(0x07060005), wait()]]),
                             (7, [[reply(0x0000AAAA, 0x0000BBBB), wait()]])], "mismatch", replier)

    add("reply-replaces-pending-message", [(6, [[send(0x07060001), wait()]]),
                                           (7, [[post(0x06830001), reply(0x0000BEEF, 0x0000CAFE), wait()]])], "mismatch",
        lambda b: require(b.seen[3].r12 == 0x0000BEEF and b.bd.peek8(rec(b, 6) + 7) == 1,
                          "the reply's word in r12, the pending message still counted"))

    add("send-to-queued-task", [(6, [[post(0x07060001), send(0x07060002), wait()]])], "walk",
        lambda b: require(b.walk[-1] == 0x00090019, "the walk at the odd address 0x00090019"))

    add("send-walks-other-queue", [(6, [[post(0x02810000), post(0x05060001), send(0x05060002), wait()]])], "walk",
        lambda b: require(len(b.walk) == 6 and b.walk[2] == rec(b, 2) + 16, "the walk through task 2's chain"))

    def walk_finds(b):
        bd = b.bd
        bd.poke(rec(b, 7) + 6, b"\x10")
        poke32(bd, 0x0F0001EC, rec(b, 7))
        poke32(bd, rec(b, 7) + 16, 0)
    add("send-walk-finds", [(6, [[send(0x07060003), wait()]]), (7, [[reply(0x01, 0x02), wait()]])], "idle",
        setup=walk_finds, changed=True)

    add("raise-class-head", [(6, [[post(0x07060001), post(0x05060001), raise_(0x07060002), wait()]]), (7, [[wait()]]),
                             (5, [[wait()]])], "idle",
        lambda b: require(b.seen[4].task == 7 and b.seen[5].task == 5, "task 7 dispatched before task 5"))

    add("raise-first-head", [(6, [[post(0x05060001), raise_(0x09810001), wait()]]), (9, [[wait()]]),
                             (5, [[wait()]])], "idle",
        lambda b: require(b.seen[2].r0 == 0xFFFFFF80 and b.seen[3].task == 9 and b.seen[4].task == 5,
                          "task 9 in the first chain, dispatched before task 5"))

    add("raise-walk-past", [(6, [[raise_(0x07060001), raise_(0x05060001), raise_(0x05060002), wait()]]), (7, [[wait()]]),
                            (5, [[wait()]])], "idle")

    add("raise-states", [(6, [[raise_(0x06060001), send(0x07060002), wait()], [wait()], [wait()]]),
                         (7, [[raise_(0x06070003), reply(0x0000C0DE, 0x0000D00D), wait()]])], "idle",
        lambda b: require(b.seen[1].r0 == 5 and b.seen[3].r0 == 2, "the destination's state, 5 and 2, in r0"))

    add("raise-post-fails", [(6, [[raise_(0x09060001), wait()]])], "idle",
        lambda b: require(b.seen[1].r0 == 0xFFFFFFFF, "-1 in r0 for a class the destination has no slot for"))

    add("raise-preempted", [(6, [[post(0x05060001), wait()], [raise_(0x05060002), wait()]]),
                            (5, [[irq(), wait()], [wait()]])],
        "idle", lambda b: require(b.seen[5].r0 == 0x18 and b.seen[6].pc == b.seen[3].pc,
                                  "raised from state 4, and resumed where IRQ6 interrupted it"))

    add("raise-empty-queue", [(6, [[raise_(0x07060001), wait()]]), (7, [[wait()]])], "idle",
        setup=lambda b: b.bd.poke(rec(b, 7) + 6, b"\x1c"), changed=True)

    def lock_attempts(b):
        r0 = [s.r0 for s in b.seen]
        require(r0[1] == 0 and r0[2] == 0 and r0[3] == 0xFFFFFFFF and r0[5] == 0 and r0[6] == 0xFFFFFFFF,
                "0 for a free lock and for its owner, -1 for another task and for the owner byte 0x86 again")
    add("lock-attempts", [(6, [[attempt(0x0B060000), attempt(0x0B060000), attempt(0x0B070000), release(0x0B060000),
                                attempt(0x0B860000), attempt(0x0B860000), release(0x0B860000), wait()]])], "idle",
        lock_attempts)

    add("trap-2c", [(6, [[trap2c(0x5A5A0001, 0x2C2C2C2C), wait()]])], "idle")
    return out


def body(b, image, programs, end, setup, check):
    bd = b.bd
    lay = build(bd, programs)
    b.marks = set(lay.place)
    ends = set(lay.irq) | set(lay.unexpected)
    setup(b)
    b.interrupt()
    b.execute(ends)
    while b.exit in lay.irq:
        ends.discard(b.exit)
        b.interrupt()
        b.execute(ends)
    require(b.seen and b.seen[0].pc == lay.address[(6, 0, -1)], "command 05 wakes task 6 into its first block")
    model = Model(image, programs, lay, b.seen[0].ram)
    model.next_block[6] = 1
    first = Regs(None, 0x06810002, None, 0)
    model.out.append(Expect(b.seen[0].pc, 6, *first, b.seen[0].ram))
    model.run(6, 0, 0, first)
    require(len(model.out) == len(b.seen), f"{len(b.seen)} marks passed, the model has {len(model.out)}")
    for i, (s, e) in enumerate(zip(b.seen, model.out)):
        where = f"mark {i} at {s.pc:08x}"
        require(s.pc == e.pc and s.task == e.task, f"{where}: the model's mark and task")
        require(all(want is None or got == want for got, want in zip(s[2:6], e[2:6])),
                f"{where}: r0 {s.r0:08x}, r11 {s.r11:08x}, r12 {s.r12:08x} and r13 {s.r13:08x} as the model has them")
        same_ram(s.ram, e.ram, image, where)
    require(model.end == end, f"the model ends at {model.end}")
    require(b.exit == {"idle": IDLE, "walk": b.address_error}.get(end, MISMATCH), f"the run ends at {b.exit:08x}")
    if end == "idle":
        same_ram(bd.peek(0x0F000000, 0x1000), model.m, image, "idle")
    if end == "walk":
        require(b.walk == model.walk, "the walk's addresses as the model has them")
    check(b)


def run_rom(revision, context):
    suite = Suite(f"messages-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered = set()
    for name, programs, end, setup, check, changed in cases():
        case = suite.case(name)
        case.info["start"] = "reset, task code written at idle" + (" and the idle state changed" if changed else "")
        try:
            b = MessagesBench(image)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
            continue
        try:
            body(b, image, programs, end, setup, check)
        except (Failure, RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        stray = b.stray_writes()
        case.check(not stray, f"a device register written outside the layer's: {stray[:4]}")
        covered.update(b.bd.coverage(0, 0x10000))
        pins.case(case, exitPc=f"{b.exit:08x}", instructions=b.bd.instructions - b.start,
                  traps=len(b.bd.log(binding.LOG_EXCEPTION)), interrupts=len(b.interrupts()), marks=len(b.seen),
                  walk=[f"{w:08x}" for w in b.walk])
        b.close()
    messages_pcs = areas.pcs(MESSAGES)
    pins.total("distinctPcs", len(covered & messages_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(messages_pcs - covered)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
