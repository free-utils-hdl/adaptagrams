#!/usr/bin/env python3
"""Print the stable failure signature of one disabled test log.

Usage: disabled-test-signature.py STATUS LOG [SIGNAL]

The signature contains what stays the same while the test fails for the same
reason: source file names and failing expressions for gtest assertions,
function and assertion condition for failed assertions, sanitizer error kind
and function for sanitizer reports, and a normalized stub for ADD_FAILURE/FAIL
messages that removes numbers (ids, coordinates, step counts).

This file is part of tools/run-disabled-tests.sh (Aksem #119); the expected
signatures live in cola/libavoid/tests/disabled-tests.txt.
"""

import os
import re
import sys


def normalize(text):
    text = re.sub(r"\s+", " ", text).strip()
    # Values (ids, coordinates, counts) must not make a signature drift.
    text = re.sub(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?", "#", text)
    return text


def source_name(path):
    # gtest prints the full source path; line numbers and checkout prefixes
    # are deliberately left out.
    path = path.strip()
    if path.startswith("Running "):
        return path
    return os.path.basename(path)


def gtest_signatures(text):
    lines = text.splitlines()
    signatures = []
    i = 0
    while i < len(lines):
        m = re.match(r"^(.+?):(\d+): (Failure|Success)$", lines[i])
        if not m or m.group(3) != "Failure":
            i += 1
            continue
        filename = source_name(m.group(1))
        # Collect the lines of this failure block up to the next failure,
        # gtest summary line, or section boundary.
        j = i + 1
        block = []
        while j < len(lines):
            if re.match(r"^.+?:\d+: (Failure|Success)$", lines[j]):
                break
            if re.match(r"^\[  (FAILED|PASSED)  \]", lines[j]):
                break
            if lines[j].startswith("[----------]") or lines[j].startswith("[==========]"):
                break
            block.append(lines[j])
            j += 1
        expr = None
        # Skip leading blank lines.
        k = 0
        while k < len(block) and not block[k].strip():
            k += 1
        if k < len(block):
            line = block[k]
            if line.startswith("Value of:"):
                expr = line.strip()
            elif line.startswith("Expected equality of these values:"):
                subexprs = []
                for extra in block[k + 1:]:
                    if re.match(r"^  \S", extra):
                        subexprs.append(extra.strip())
                    elif extra.startswith("    Which is:"):
                        continue
                    elif extra.strip():
                        if subexprs:
                            break
                    else:
                        if subexprs:
                            break
                if subexprs:
                    expr = "Expected equality of these values: " + " == ".join(subexprs)
                else:
                    expr = "Expected equality of these values:"
            elif line.startswith("Expected:"):
                expr = line.split(", actual:", 1)[0].strip()
            elif line.strip() == "Failed":
                # ADD_FAILURE() / FAIL(): keep the message text without
                # numbers.  If there is no message, the expression is just
                # "Failed".
                message = ""
                for extra in block[k + 1:]:
                    if extra.strip():
                        message = normalize(extra)
                        break
                expr = "Failed" + (": " + message if message else "")
        if expr is None:
            expr = "Failure"
        # Keep the expression text itself (including literal constants in it);
        # the printed actual values after ", actual:" were already removed.
        expr_text = re.sub(r"\s+", " ", expr).strip()
        signature = "%s: %s" % (filename, expr_text)
        signatures.append(signature)
        i = j
    return sorted(set(signatures))


def crash_signatures(text, signal):
    signatures = []
    for line in text.splitlines():
        # glibc assert(): "binary: file.cpp:12: func: Assertion `expr' failed."
        # libc++/other: "func(...): Assertion `expr' failed."
        m = re.search(r"Assertion [`'](.*?)[`'] failed", line)
        if m:
            cond = normalize(m.group(1))
            prefix = line[:m.start()].rstrip().rstrip(":")
            parts = prefix.split(": ")
            func = parts[-1].strip() if parts else ""
            # On glibc the prefix is "binary: file.cpp:line: function"; drop
            # the path/line parts and keep the function.
            if re.match(r"^[^:]+\.(?:cpp|c|cc|h):\d+$", func):
                pass
            signature = (func + ": " if func else "") + \
                "Assertion `%s' failed" % cond
            signatures.append(signature)
            continue
        # MSVC / UCRT assert(): "Assertion failed: expr, file ..., line ..."
        m = re.match(r"^Assertion failed:\s*(.*?),\s*file .*?, line \d+", line)
        if m:
            signatures.append("Assertion failed: " + normalize(m.group(1)))
    if not signatures and signal:
        signatures.append("signal %s" % signal)
    if not signatures:
        signatures.append("CRASH")
    return sorted(set(signatures))


def sanitizer_signatures(text):
    signatures = []
    # AddressSanitizer / LeakSanitizer SUMMARY lines:
    # SUMMARY: AddressSanitizer: heap-use-after-free /path/file.cpp:12 in func
    summaries = re.findall(
        r"^SUMMARY:\s*AddressSanitizer:\s*(.*)$", text, re.MULTILINE)
    leak_block = False
    for line in summaries:
        line = line.strip()
        leak = re.match(r"^(.*byte\(s\) leaked.*)$", line)
        if leak:
            leak_block = True
            continue
        m_asu = re.match(r"^([\w-]+)\s+.*?\s+in\s+(.+)$", line)
        if m_asu:
            kind = m_asu.group(1)
            func = m_asu.group(2).strip()
            # Strip a possible "(...)" arguments? Keep the function symbol as
            # ASan prints it, without discriminators/offsets.
            func = func.split("+", 1)[0].strip()
            signatures.append("%s in %s" % (kind, func))
            continue
        # Unknown ASan summary: keep its kind/text without addresses/values.
        signatures.append(normalize(line))
    # UndefinedBehaviorSanitizer: "file.cpp:12:3: runtime error: ..."
    for m in re.finditer(r"^.*?:\d+:\d+: runtime error: (.*)$", text,
            re.MULTILINE):
        msg = m.group(1).strip()
        # Drop a trailing object address/value if present.
        signatures.append("runtime error: " + normalize(msg))
    # Leaks: one signature per direct/indirect leak, using the first useful
    # stack frame (an Avoid:: frame, otherwise the test frame).  Summary bytes
    # and counts are deliberately excluded.
    if "LeakSanitizer" in text or leak_block:
        current_kind = None
        current_frame = None
        leaks = []

        def flush():
            nonlocal current_kind, current_frame
            if current_kind is not None:
                leaks.append("%s leak: %s" % (current_kind,
                        current_frame or "unknown"))
            current_kind = None
            current_frame = None

        for line in text.splitlines():
            m = re.match(r"^(Direct|Indirect) leak of ", line)
            if m:
                flush()
                current_kind = m.group(1).lower()
                continue
            if current_kind is not None and current_frame is None:
                fm = re.match(r"^\s*#\d+\s+0x[0-9a-fA-F]+\s+in\s+(.+)$", line)
                if fm:
                    func = fm.group(1).split("+", 1)[0].strip()
                    # Prefer the first Avoid:: frame; otherwise keep a useful
                    # non-allocator frame (for a direct leak, the test body).
                    avoid = "Avoid::" in func
                    if avoid and "Avoid::" not in (current_frame or ""):
                        current_frame = func
                    elif current_frame is None:
                        current_frame = func
                    elif current_frame.startswith(
                            ("operator new", "operator delete", "malloc",
                             "calloc", "realloc")) and not avoid:
                        current_frame = func
            if re.match(r"^SUMMARY:", line):
                flush()
        flush()
        signatures.extend(leaks)
    if not signatures:
        # A sanitizer was detected by the script but no known report parsed.
        signatures.append("SANITIZER")
    return sorted(set(signatures))


def main():
    if len(sys.argv) < 3:
        print("usage: disabled-test-signature.py STATUS LOG [SIGNAL]",
                file=sys.stderr)
        return 2
    status = sys.argv[1]
    log = sys.argv[2]
    signal = sys.argv[3] if len(sys.argv) > 3 else ""
    try:
        text = open(log, encoding="utf-8", errors="replace").read()
    except OSError:
        text = ""
    if status == "FAIL":
        signatures = gtest_signatures(text)
        if "Failure" not in text:
            # Not a gtest assertion (for example a direct exit(1)): keep a
            # stable marker instead of values.
            signatures = ["FAIL"]
    elif status == "CRASH":
        signatures = crash_signatures(text, signal)
    elif status == "SANITIZER":
        signatures = sanitizer_signatures(text)
    elif status == "PASS":
        signatures = []
    elif status == "TIMEOUT":
        signatures = ["timeout"]
    else:
        signatures = ["ERROR"]
    out = "; ".join(signatures)
    out = out.replace("\t", " ").replace("\n", " ")
    print(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
