#!/usr/bin/env python3
"""Actual Python transport ↔ actual firmware SPI state machine; DMA, bus and CAN peripherals are simulated."""

import binascii
import ctypes
import importlib
import json
from pathlib import Path
import random
import subprocess
import sys
import threading
import types
from contextlib import contextmanager

root = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve()
out.mkdir(parents=True, exist_ok=True)
stub = out / "spi-host-shim" / "board" / "drivers"
stub.mkdir(parents=True, exist_ok=True)
(stub / "drivers.h").write_text("""#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "board/comms_definitions.h"
#include "board/crc.h"
#define SPI_BUF_SIZE 4096U
#define MIN(a,b) ((a)<(b)?(a):(b))
static uint8_t uid[12] = {1,2,3,4,5,6,7,8,9,10,11,12};
#define UID_BASE uid
#define USB_PID 0xcc
static uint8_t hw_type = 9;
""")
(out / "spi-host-shim" / "loop.c").write_text("""#include "board/drivers/spi.h"
static uint8_t queued[4096];
static uint16_t queued_len;
static uint16_t received;
static uint8_t can_loop[65536];
static uint32_t can_len, can_pos;
static uint32_t writes, controls;
int comms_control_handler(ControlPacket_t *req, uint8_t *resp) {
  controls++;
  uint16_t n = req->length < 64 ? req->length : 64;
  for (uint16_t i=0;i<n;i++) resp[i] = (uint8_t)(req->request+i);
  return n;
}
int comms_can_read(uint8_t *resp, uint32_t n) {
  uint32_t size = n < can_len-can_pos ? n : can_len-can_pos;
  memcpy(resp, can_loop+can_pos, size); can_pos+=size;
  return (int)size;
}
void comms_can_write(const uint8_t *data, uint32_t len) {
  if (can_len+len > sizeof(can_loop)) __builtin_trap();
  memcpy(can_loop+can_len,data,len); can_len+=len; writes++;
}
void comms_endpoint2_write(const uint8_t *data, uint32_t len) { (void)data; (void)len; }
void llspi_init(void) {}
void llspi_queue(const uint8_t *data, uint16_t n) { memcpy(queued,data,n); queued_len=n; }
uint16_t llspi_rx_count(void) { return received; }
void loop_init(void) { spi_init(); can_tx_comms_resume_spi(); }
void loop_exchange(const uint8_t *tx, uint8_t *rx, uint16_t n) {
  memset(rx,0,n); memcpy(rx,queued,n < queued_len ? n : queued_len);
  memcpy(spi_buf_rx,tx,n); received=n; spi_cs_rising();
  can_tx_comms_resume_spi();
}
uint32_t loop_writes(void) { return writes; }
uint32_t loop_controls(void) { return controls; }
uint32_t loop_errors(void) { return spi_error_count; }
void loop_ready(bool ready) { spi_can_tx_ready=ready; }
""")
libpath = out / "spi-host-shim" / "spi-loop.dylib"
subprocess.run(
  [
    "clang",
    "-shared",
    "-fPIC",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-fsanitize=undefined",
    "-I" + str(stub.parents[1]),
    "-I" + str(root),
    str(libpath.parent / "loop.c"),
    "-o",
    str(libpath),
  ],
  check=True,
)
lib = ctypes.CDLL(str(libpath))
lib.loop_exchange.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint16]
lib.loop_ready.argtypes = [ctypes.c_bool]
lib.loop_init()
# Import the actual production module without triggering top-level Panda's hardware dependencies.
pkg = types.ModuleType("loop_panda")
pkg.__path__ = [str(root / "python")]
sys.modules[pkg.__name__] = pkg
s = importlib.import_module("loop_panda.spi")


class Bus:
  def __init__(self):
    self.lock = threading.Lock()
    self.corrupt = 0
    self.quiet = False

  @contextmanager
  def acquire(self):
    with self.lock:
      yield self

  def xfer(self, data):
    tx = bytes(data)
    rx = ctypes.create_string_buffer(len(tx))
    lib.loop_exchange(tx, rx, len(tx))
    result = rx.raw
    if self.quiet:
      return bytes(len(tx))
    if self.corrupt and result[0] == s.ACK:
      self.corrupt -= 1
      result = result[:-1] + bytes([result[-1] ^ 1])
    return result

  xfer2 = xfer

  def close(self):
    pass


bus = Bus()
handle = s.PandaSpiHandle.__new__(s.PandaSpiHandle)
handle.dev = bus
results = []


def check(name, fn):
  fn()
  results.append(name)


def packet(ep, identity, data=b"", rx=64):
  raw = s.REQ_HEADER.pack(ep, identity, len(data), rx) + data
  return raw + s.CRC.pack(binascii.crc32(raw))


def transact(raw, n):
  for _ in range(20):
    if bus.xfer(raw)[0] == s.SLAVE_READY:
      break
  else:
    raise AssertionError("never ready")
  return bus.xfer(bytes([s.POLL]) * n)


def info():
  assert handle.get_info() == bytes(range(1, 13)) + b"\x09\xcc"


check("info_identity_and_crc", info)


def control():
  for n in (0, 1, 8, 64):
    got = handle.controlRead(0, 0x52, 0, 0, n)
    assert got == bytes((0x52 + i) & 255 for i in range(n))


check("control_truncation", control)


def duplicate():
  raw = packet(3, 1, b"abc", 11)
  before = lib.loop_writes()
  assert transact(raw, 11)[0] == s.ACK
  assert transact(raw, 11)[0] == s.ACK
  assert lib.loop_writes() == before + 1
  assert transact(packet(3, 1, b"def", 11), 11)[0] == s.ACK
  assert lib.loop_writes() == before + 2


check("duplicate_exactly_once_and_changed_crc", duplicate)


def corrupt_request():
  raw = packet(0, 2, b"\x52" + b"\0" * 6)
  before = lib.loop_controls()
  errs = lib.loop_errors()
  got = transact(raw[:-1] + bytes([raw[-1] ^ 1]), 64)
  assert got[0] == s.SLAVE_READY
  assert lib.loop_controls() == before and lib.loop_errors() == errs + 1
  info()


check("bad_request_crc_and_recovery", corrupt_request)


def abandoned():
  raw = packet(0, 3, b"\x52" + b"\0" * 6)
  transact(raw, 8)
  info()
  randomizer = random.Random(22)
  for n in (1, 8, 12, 128, 4096):
    bus.xfer(randomizer.randbytes(n))
  info()


check("abandoned_partial_garbage_and_recovery", abandoned)


def bounds():
  for n in (0, 10, 4097):
    assert transact(packet(0, 100 + n, b"\x52" + b"\0" * 6, n), 64)[0] == s.SLAVE_READY
  for n in (1, 1013, 1014, 4032):
    assert len(handle.bulkRead(0xAB, n)) == n


check("response_bounds_and_chunk_sizes", bounds)


def corrupt_response():
  bus.corrupt = 1
  info()
  assert bus.corrupt == 0


check("bad_response_crc_retry", corrupt_response)


def can_chunks():
  # Empty earlier raw CAN bytes, then verify large split transfer content and write count.
  handle.bulkRead(1, 64000)
  data = bytes(range(256)) * 40
  before = lib.loop_writes()
  assert handle.bulkWrite(3, data) == len(data)
  assert handle.bulkRead(1, len(data)) == data
  assert lib.loop_writes() == before + 3


check("large_bulk_can_roundtrip_exactly_once", can_chunks)


def nack():
  try:
    handle.bulkWrite(0xAC, b"abc", timeout=1)
  except s.PandaSpiNackResponse:
    pass
  else:
    raise AssertionError("missing NACK")
  info()


check("nack_timeout_and_recovery", nack)


def timeout():
  bus.quiet = True
  try:
    try:
      handle.get_info()
    except s.PandaSpiMissingAck:
      pass
    else:
      raise AssertionError("missing timeout")
  finally:
    bus.quiet = False
  info()


check("silent_bus_timeout_and_recovery", timeout)


def threads():
  errors = []

  def worker():
    try:
      for _ in range(100):
        info()
    except Exception as e:
      errors.append(repr(e))

  workers = [threading.Thread(target=worker) for _ in range(4)]
  for t in workers:
    t.start()
  for t in workers:
    t.join()
  assert not errors, errors


check("four_clients_400_info_transactions", threads)
result = {
  "passed": len(results),
  "checks": results,
  "physical_spi": False,
  "peripherals_simulated": ["DMA/CS", "CAN queue", "control endpoints"],
  "panda_source": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip(),
}
(out / "SPI_LOOP_RESULT.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
