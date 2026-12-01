"""The SDK sender must enforce its own hard limits on application filter outputs."""

import ctypes
import subprocess
import time
from importlib.resources import files

import pytest

libpytianji = pytest.importorskip("libpytianji")


def test_filtered_jump_faults_without_enqueuing_it(tmp_path):
    fixture = tmp_path / "invalid_filter.so"
    source = """
#include "command_filter.h"
#include <string.h>
static enum TianjiFilterDecision evaluate(void *context, const struct TianjiCommandStep *step,
                                         struct TianjiFilteredStep *out) {
    memcpy(out->accepted, step->candidate, sizeof(out->accepted));
    if (!step->initial) out->accepted[0] += 0.5;
    return TIANJI_SEND;
}
struct TianjiCommandFilter filter = {0, evaluate};
"""
    subprocess.run(
        ["cc", "-shared", "-fPIC", "-I", str(files(libpytianji) / "include"), "-x", "c", "-", "-o", fixture],
        input=source,
        text=True,
        check=True,
    )
    library = ctypes.CDLL(str(fixture))
    pointer = ctypes.addressof(ctypes.c_char.in_dll(library, "filter"))
    make_capsule = ctypes.PYFUNCTYPE(ctypes.py_object, ctypes.c_void_p, ctypes.c_char_p, ctypes.c_void_p)(
        ("PyCapsule_New", ctypes.pythonapi)
    )
    native = libpytianji.NativeTianjiController("127.0.0.1", "unused", simulate=True)
    native.set_command_filter(make_capsule(pointer, b"libpytianji.command_filter.v1", None))
    native.set_recording_enabled(True)
    native.start()
    try:
        native.request_joint_trajectory([0.005] + [0.0] * 6, [0.0] * 7, 0.3)
        deadline = time.monotonic() + 2
        while not (status := native.get_status().as_dict())["fault_code"]:
            assert time.monotonic() < deadline
            time.sleep(0.005)
        assert "single-step jump limit" in status["fault_message"]
        sent = [event["q"] for event in native.drain_recording_events() if event["event"] == "sdk_enqueue"]
        assert all(q[0] == 0.0 for q in sent)
    finally:
        native.stop()
