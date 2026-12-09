import argparse
import csv
import os
import re
import statistics
import sys
from collections import Counter

DEFAULT_FRAME_RATE = None              # None = auto-detect; grouping tolerance = 1e6 / fps / 2 us
DEFAULT_TSP_RANGE_THRESHOLD = 5000.0  # us; in-group range >= this -> abnormal
DEFAULT_TIMESTAMP_SOURCE = "auto"     # global | device | auto
DEFAULT_FRAME_NUM_SOURCE = "auto"     # hw | sw | auto (drop detection)

CSV_NAME_RE = re.compile(r"^sync_(.+)_dev(\d+)_(.+)\.csv$", re.IGNORECASE)


# --------------------------------------------------------------------------- #
# Data structures
# --------------------------------------------------------------------------- #
class FrameRecord:
    """One parsed CSV row; lives only while its match round is being processed."""
    __slots__ = ("row_id", "sw_frame_num", "hw_frame_num",
                 "system_ts", "device_ts", "global_ts")

    def __init__(self, row_id, sw_frame_num, hw_frame_num,
                 system_ts, device_ts, global_ts):
        self.row_id = row_id
        self.sw_frame_num = sw_frame_num
        self.hw_frame_num = hw_frame_num
        self.system_ts = system_ts
        self.device_ts = device_ts
        self.global_ts = global_ts

    def ts(self, source):
        return self.global_ts if source == "global" else self.device_ts


class DropStats:
    """Sequential drop scan over one frame-number column, in file order
    (frame numbers are expected to be increasing)."""
    __slots__ = ("missing", "count", "first_num", "_last")

    def __init__(self):
        self.missing = []
        self.count = 0
        self.first_num = None
        self._last = None

    def add(self, num):
        if num == -1:
            return
        self.count += 1
        if self.first_num is None:
            self.first_num = num
        if self._last is not None:
            if num > self._last + 1:
                self.missing.extend(range(self._last + 1, num))
            # num <= self._last (counter reset / duplicate): restart the
            # baseline without counting the overlap as drops
        self._last = num


class StreamStats:
    """Pass-1 metadata and statistics for one CSV. Holds no frame data."""
    __slots__ = ("index", "sn", "sensor", "path", "frame_count",
                 "global_min", "global_max", "global_valid",
                 "device_min", "device_max", "device_valid",
                 "hw_valid", "sw_valid",
                 "gap_hist", "hw_drops", "sw_drops")

    def __init__(self, index, sn, sensor, path):
        self.index = index
        self.sn = sn
        self.sensor = sensor
        self.path = path
        self.frame_count = 0
        self.global_min = None
        self.global_max = None
        self.global_valid = False
        self.device_min = None
        self.device_max = None
        self.device_valid = False
        self.hw_valid = False
        self.sw_valid = False
        self.gap_hist = Counter()   # system_ts gap value -> count
        self.hw_drops = DropStats()
        self.sw_drops = DropStats()

    def is_ts_valid(self, source):
        return self.global_valid if source == "global" else self.device_valid

    def ts_range(self, source):
        if source == "global":
            return self.global_min, self.global_max
        return self.device_min, self.device_max


class MinMax:
    """Running min/max accumulator."""
    __slots__ = ("lo", "hi")

    def __init__(self):
        self.lo = None
        self.hi = None

    def add(self, value):
        if self.lo is None or value < self.lo:
            self.lo = value
        if self.hi is None or value > self.hi:
            self.hi = value


def fmt_pct(part, total, min_digits=1):
    """Percentage text; keeps adding decimals when a non-zero value would
    otherwise round to zero (e.g. 383 / 10511865 -> 0.0036%)."""
    value = 100.0 * part / total if total else 0.0
    text = "%.*f" % (min_digits, value)
    if part:
        for digits in range(min_digits, min_digits + 6):
            text = "%.*f" % (digits, value)
            if float(text) != 0.0:
                break
    return text


# --------------------------------------------------------------------------- #
# Pass 1: streaming scan (metadata + statistics, no frame storage)
# --------------------------------------------------------------------------- #
CAPTURE_COLUMN_ALIASES = {
    "rowId": "row_id",
    "swNum": "sw_frame_num",
    "hwNum": "hw_frame_num",
    "systemUs": "system_ts_us",
    "deviceUs": "device_ts_us",
    "globalUs": "global_ts_us",
}


def _capture_column_index(header):
    col_index = {name: i for i, name in enumerate(header)}
    for name, legacy_name in CAPTURE_COLUMN_ALIASES.items():
        if legacy_name in col_index:
            col_index.setdefault(name, col_index[legacy_name])
    return col_index


def _row_field(row, col_index, name):
    i = col_index.get(name)
    if i is None or i >= len(row):
        return None
    return row[i]


def _int_field(row, col_index, name, default):
    v = _row_field(row, col_index, name)
    return int(v) if v not in (None, "") else default


def scan_stream(path, index, sn, sensor):
    """Single pass over one CSV collecting frame count, timestamp validity and
    ranges, the system_ts gap histogram, and frame-number drop stats."""
    st = StreamStats(index, sn, sensor, path)
    frame_count = 0
    global_min = global_max = None
    device_min = device_max = None
    global_valid = device_valid = False
    hw_valid = sw_valid = False
    last_sys = None
    gap_hist = Counter()
    hw_drops = DropStats()
    sw_drops = DropStats()

    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header is None:
            return st
        col_index = _capture_column_index(header)

        for row in reader:
            if not row:
                continue
            if _row_field(row, col_index, "globalUs") in (None, "") and \
               _row_field(row, col_index, "deviceUs") in (None, ""):
                continue
            sw = _int_field(row, col_index, "swNum", -1)
            hw = _int_field(row, col_index, "hwNum", -1)
            system_ts = _int_field(row, col_index, "systemUs", 0)
            device_ts = _int_field(row, col_index, "deviceUs", 0)
            global_ts = _int_field(row, col_index, "globalUs", 0)

            frame_count += 1
            if global_min is None or global_ts < global_min:
                global_min = global_ts
            if global_max is None or global_ts > global_max:
                global_max = global_ts
            if device_min is None or device_ts < device_min:
                device_min = device_ts
            if device_max is None or device_ts > device_max:
                device_max = device_ts
            if global_ts != 0:
                global_valid = True
            if device_ts != 0:
                device_valid = True
            if last_sys is not None and 0 < system_ts - last_sys < 1000000:
                gap_hist[system_ts - last_sys] += 1
            last_sys = system_ts

            if sw != -1:
                sw_valid = True
            if hw != -1:
                hw_valid = True
            sw_drops.add(sw)
            hw_drops.add(hw)

    st.frame_count = frame_count
    st.global_min = global_min
    st.global_max = global_max
    st.global_valid = global_valid
    st.device_min = device_min
    st.device_max = device_max
    st.device_valid = device_valid
    st.hw_valid = hw_valid
    st.sw_valid = sw_valid
    st.gap_hist = gap_hist
    st.hw_drops = hw_drops
    st.sw_drops = sw_drops
    return st


def discover_csv(data_dir):
    """Match sync CSV filenames and run the Pass-1 scan on each file.
    Returns ({sensor: {index: StreamStats}}, found_count, conflicts)."""
    result = {}
    found = 0
    conflicts = []
    device_serials = {}
    stream_files = set()
    for name in sorted(os.listdir(data_dir)):
        m = CSV_NAME_RE.match(name)
        if not m:
            continue
        sensor = m.group(1).lower()
        index = int(m.group(2))
        sn = m.group(3)
        previous_sn = device_serials.get(index)
        if previous_sn is not None and previous_sn.casefold() != sn.casefold():
            conflicts.append("dev%d: SN %s and SN %s (%s)" % (index, previous_sn, sn, name))
            continue
        device_serials[index] = sn

        stream_key = (index, sensor)
        if stream_key in stream_files:
            conflicts.append("dev%d %s: duplicate stream file %s" % (index, sensor, name))
            continue
        stream_files.add(stream_key)

        path = os.path.join(data_dir, name)
        try:
            st = scan_stream(path, index, sn, sensor)
        except (OSError, ValueError, KeyError) as e:
            print("WARN: failed to read %s: %s" % (name, e))
            continue
        if sensor not in result:
            result[sensor] = {}
        result[sensor][index] = st
        found += 1
    return result, found, conflicts


def histogram_median(hist):
    """Exact median of the multiset represented by a value -> count mapping of
    integers (equals statistics.median of the fully expanded list)."""
    n = sum(hist.values())
    if n == 0:
        return None
    lo_rank = (n - 1) // 2
    hi_rank = n // 2
    lo = hi = None
    cum = 0
    for value, cnt in sorted(hist.items()):
        if lo is None and cum + cnt > lo_rank:
            lo = value
        if hi is None and cum + cnt > hi_rank:
            hi = value
        if lo is not None and hi is not None:
            break
        cum += cnt
    return (lo + hi) / 2


def detect_fps(sensors_data):
    """Detect frame rate from the median of per-stream median frame intervals.
    Returns fps or None if there is not enough data."""
    medians = []
    for sensor in sensors_data:
        for st in sensors_data[sensor].values():
            if sum(st.gap_hist.values()) >= 5:
                medians.append(histogram_median(st.gap_hist))
    if not medians:
        return None
    return round(1e6 / statistics.median(medians), 2)


# --------------------------------------------------------------------------- #
# Pass 2: streaming reader and matcher
# --------------------------------------------------------------------------- #
class FrameReader:
    """Streams one CSV and exposes only the current head frame.
    Matching relies on rows being sorted by the chosen timestamp."""
    __slots__ = ("stats", "ts_source", "_file", "_reader", "_col_index",
                 "_head", "_eof")

    def __init__(self, stats, ts_source):
        self.stats = stats
        self.ts_source = ts_source
        self._file = None
        self._reader = None
        self._col_index = {}
        self._head = None
        self._eof = False

    def open(self):
        self._file = open(self.stats.path, "r", encoding="utf-8-sig", newline="")
        self._reader = csv.reader(self._file)
        header = next(self._reader, None)
        if header is not None:
            self._col_index = _capture_column_index(header)
        return self

    def close(self):
        if self._file is not None:
            self._file.close()
            self._file = None

    def _next_record(self):
        for row in self._reader:
            if not row:
                continue
            if _row_field(row, self._col_index, "globalUs") in (None, "") and \
               _row_field(row, self._col_index, "deviceUs") in (None, ""):
                continue
            return FrameRecord(
                _int_field(row, self._col_index, "rowId", 0),
                _int_field(row, self._col_index, "swNum", -1),
                _int_field(row, self._col_index, "hwNum", -1),
                _int_field(row, self._col_index, "systemUs", 0),
                _int_field(row, self._col_index, "deviceUs", 0),
                _int_field(row, self._col_index, "globalUs", 0))
        return None

    def head(self):
        """Current frame, or None at end of stream."""
        if self._head is None and not self._eof:
            self._head = self._next_record()
            if self._head is None:
                self._eof = True
        return self._head

    def head_ts(self):
        rec = self.head()
        return rec.ts(self.ts_source) if rec is not None else None

    def advance(self):
        self._head = None


class CsvSink:
    """Output CSV created lazily on the first row (empty results write no file)."""
    __slots__ = ("path", "header", "rows", "_file", "_writer")

    def __init__(self, path, header):
        self.path = path
        self.header = header
        self.rows = 0
        self._file = None
        self._writer = None

    def write(self, values):
        if self._file is None:
            base = os.path.dirname(self.path)
            if base:
                os.makedirs(base, exist_ok=True)
            self._file = open(self.path, "w", encoding="utf-8-sig", newline="")
            self._writer = csv.writer(self._file)
            self._writer.writerow(self.header)
        self._writer.writerow(values)
        self.rows += 1

    def close(self):
        if self._file is not None:
            self._file.close()
            self._file = None


def match_streaming(readers, half_gap_us, on_group, on_fail):
    """Greedy grouping over per-device stream heads: each round picks the
    earliest head as the anchor; if every device head falls within the
    half-frame interval they form one group, otherwise the anchor frame is
    unmatched and dropped.

    This is equivalent to the previous in-memory pointer walk: the anchor is
    always the minimum head timestamp, so each other device can only ever
    match its own head (never a later frame), and both sides advance by at
    most one frame per round.

    Returns (group_count, fail_count)."""
    group_count = 0
    fail_count = 0
    n = len(readers)
    while True:
        anchor = -1
        anchor_ts = None
        for i in range(n):
            t = readers[i].head_ts()
            if t is not None and (anchor_ts is None or t < anchor_ts):
                anchor_ts = t
                anchor = i
        if anchor == -1:
            break

        ok = True
        for i in range(n):
            t = readers[i].head_ts()
            if t is None or t - anchor_ts > half_gap_us:
                ok = False
                break

        if ok:
            on_group([r.head() for r in readers])
            group_count += 1
            for r in readers:
                r.advance()
        else:
            on_fail(readers[anchor], readers[anchor].head())
            fail_count += 1
            readers[anchor].advance()
    return group_count, fail_count


# --------------------------------------------------------------------------- #
# Analysis
# --------------------------------------------------------------------------- #
def resolve_ts_source(requested, devices, sensor, lines):
    """Resolve the time base from the request and data validity across all devices."""
    global_valid = all(d.is_ts_valid("global") for d in devices)
    device_valid = all(d.is_ts_valid("device") for d in devices)
    chosen = requested
    notes = []
    if requested == "auto":
        if global_valid:
            chosen = "global"
        elif device_valid:
            chosen = "device"
            notes.append("Auto-degraded to device timestamps (globalUs all 0, device may not support global timestamp)")
        else:
            chosen = "device"
            notes.append("WARN: both global and device timestamps are abnormal; still matching on device")
    elif requested == "global" and not global_valid:
        invalid = [d.index for d in devices if not d.is_ts_valid("global")]
        notes.append("WARN: global selected but dev%s has all-zero globalUs" % invalid)
    elif requested == "device" and not device_valid:
        notes.append("WARN: device timestamps are abnormal")
    for n in notes:
        lines.append("  " + n)
    if chosen == "device":
        lines.append("  [%s] RISK: matching on DEVICE timestamps - device clocks are per-device;"
                     " without clock sync during capture, cross-device diffs include clock"
                     " offset/drift, indicative only." % sensor.upper())
    return chosen


def resolve_per_device_ts(requested, streams):
    """Resolve the pairing time base for the depth/color streams of ONE device."""
    global_valid = all(s.is_ts_valid("global") for s in streams)
    if requested == "auto":
        return ("global", "") if global_valid else ("device", " - globalUs all 0")
    if requested == "global" and not global_valid:
        return "global", " - WARN globalUs all 0"
    return requested, ""


class DeviceTriggerReader:
    """Streams complete trigger groups made from all streams of one device."""
    def __init__(self, index, streams, ts_source, half_gap_us, on_unmatched):
        self.index = index
        self.ts_source = ts_source
        self.half_gap_us = half_gap_us
        self.streams = streams
        self.on_unmatched = on_unmatched
        self.readers = {name: FrameReader(stats, ts_source).open()
                        for name, stats in streams.items()}
        self._head = None

    def close(self):
        for reader in self.readers.values():
            reader.close()

    def _next_group(self):
        while True:
            frames = {name: reader.head() for name, reader in self.readers.items()}
            available = [(frame.ts(self.ts_source), name)
                         for name, frame in frames.items() if frame is not None]
            if not available:
                return None
            anchor_ts, anchor_name = min(available)
            if all(frame is not None and frame.ts(self.ts_source) - anchor_ts <= self.half_gap_us
                   for frame in frames.values()):
                for reader in self.readers.values():
                    reader.advance()
                return anchor_ts, frames
            frame = self.readers[anchor_name].head()
            self.on_unmatched(self.index, anchor_name, self.streams[anchor_name], frame)
            self.readers[anchor_name].advance()

    def head(self):
        if self._head is None:
            self._head = self._next_group()
        return self._head

    def head_ts(self):
        group = self.head()
        return group[0] if group is not None else None

    def advance(self):
        self._head = None


def analyze_multi_device_groups(sensors_data, requested_ts, half_gap_us, threshold, lines, out_dir):
    """Match complete per-device trigger groups across devices."""
    indices = sorted(set(index for streams in sensors_data.values() for index in streams))
    common_sensors = sorted(sensor for sensor, devices in sensors_data.items()
                            if all(index in devices and devices[index].frame_count for index in indices))
    lines.append("\n========== Multi-device sync ==========")
    if len(indices) < 2 or not common_sensors:
        lines.append("    Fewer than 2 devices or no common configured streams, skip")
        return

    all_streams = [sensors_data[sensor][index] for index in indices for sensor in common_sensors]
    ts_source = resolve_ts_source(requested_ts, all_streams, "multi-device sync", lines)
    local_unmatched = Counter()
    sinks = {}
    failed_sinks = {}
    abnormal = Counter()
    failed = Counter()
    for sensor in common_sensors:
        header = ["groupId", "diffGlobalUs", "diffDeviceUs"]
        for index in indices:
            header += ["dev%dSwNum" % index, "dev%dHwNum" % index, "dev%dSystemUs" % index,
                       "dev%dGlobalUs" % index, "dev%dDeviceUs" % index]
        sinks[sensor] = CsvSink(os.path.join(out_dir, "sync_matched_%s.csv" % sensor), header)
        failed_sinks[sensor] = CsvSink(
            os.path.join(out_dir, "sync_failed_%s.csv" % sensor),
            ["stage", "devIndex", "sn", "rowId", "swNum", "hwNum", "systemUs", "deviceUs", "globalUs"])

    def on_device_unmatched(index, sensor, stats, frame):
        local_unmatched[sensor] += 1
        failed_sinks[sensor].write([
            "deviceLocal", index, stats.sn, frame.row_id, frame.sw_frame_num,
            frame.hw_frame_num, frame.system_ts, frame.device_ts, frame.global_ts])

    readers = [DeviceTriggerReader(
        index, {sensor: sensors_data[sensor][index] for sensor in common_sensors}, ts_source, half_gap_us,
        on_device_unmatched)
        for index in indices]

    def on_group(device_groups):
        group_id = sinks[common_sensors[0]].rows
        for sensor in common_sensors:
            frames = [group[1][sensor] for group in device_groups]
            global_values = [frame.global_ts for frame in frames]
            device_values = [frame.device_ts for frame in frames]
            row = [group_id,
                   max(global_values) - min(global_values) if all(global_values) else "",
                   max(device_values) - min(device_values) if all(device_values) else ""]
            for frame in frames:
                row += [frame.sw_frame_num, frame.hw_frame_num, frame.system_ts,
                        frame.global_ts, frame.device_ts]
            sinks[sensor].write(row)
            timestamps = [frame.ts(ts_source) for frame in frames]
            if max(timestamps) - min(timestamps) >= threshold:
                abnormal[sensor] += 1

    def on_fail(reader, device_group):
        for sensor, frame in device_group[1].items():
            stats = reader.streams[sensor]
            failed_sinks[sensor].write([
                "crossDevice", reader.index, stats.sn, frame.row_id, frame.sw_frame_num,
                frame.hw_frame_num, frame.system_ts, frame.device_ts, frame.global_ts])
            failed[sensor] += 1

    try:
        groups, unmatched = match_streaming(readers, half_gap_us, on_group, on_fail)
    finally:
        for reader in readers:
            reader.close()
        for sink in sinks.values():
            sink.close()
        for sink in failed_sinks.values():
            sink.close()

    lines.append("    Devices          : %s" % ", ".join("dev%d" % index for index in indices))
    lines.append("    Common streams   : %s" % ", ".join(common_sensors))
    for sensor, devices in sorted(sensors_data.items()):
        if sensor not in common_sensors:
            unavailable = [index for index in indices
                           if index not in devices or not devices[index].frame_count]
            lines.append("    Excluded stream  : %s (missing or empty on dev%s)" % (sensor, unavailable))
    device_group_count = groups * len(indices) + unmatched
    lines.append("    Device-local stream grouping:")
    for sensor in common_sensors:
        sensor_streams = sensors_data[sensor]
        captured = sum(sensor_streams[index].frame_count for index in indices)
        lines.append("      %-16s: %d frames captured, %d not grouped" %
                     (sensor, captured, local_unmatched[sensor]))
        for index in indices:
            stats = sensor_streams[index]
            lines.append("        dev%d(%s): %d frames" % (index, stats.sn, stats.frame_count))
        t_min = min(stats.ts_range(ts_source)[0] for stats in sensor_streams.values())
        t_max = max(stats.ts_range(ts_source)[1] for stats in sensor_streams.values())
        duration_s = (t_max - t_min) / 1e6
        if duration_s > 0:
            min_frames = min(stats.frame_count for stats in sensor_streams.values())
            lines.append("        Duration: %.3f s  (~%.2f fps)" % (duration_s, min_frames / duration_s))

    lines.append("    Cross-device group completeness: %s%% (%d matched groups, %d unmatched device groups; "
                 "%d / %d per-device groups matched)" %
                 (fmt_pct(groups * len(indices), device_group_count), groups, unmatched,
                  groups * len(indices), device_group_count))
    for sensor in common_sensors:
        lines.append("      %s:" % sensor)
        lines.append("        Abnormal (>= %.0fus): %s%% (%d / %d)" %
                     (threshold, fmt_pct(abnormal[sensor], groups), abnormal[sensor], groups))
        lines.append("        Cross-device unmatched frames: %d" % failed[sensor])
        if local_unmatched[sensor] or failed[sensor]:
            lines.append("        Failed CSV: %s" % failed_sinks[sensor].path)
        if groups:
            lines.append("        Matched CSV: %s (%d groups)" % (sinks[sensor].path, groups))


def derive_pairings(sensors_data):
    """Pair up every two sensors that coexist on the same device, e.g.
    depth/color or color_left/color_right."""
    names = sorted(sensors_data)
    pairings = []
    for i, first in enumerate(names):
        for second in names[i + 1:]:
            for index in sensors_data[first]:
                if index in sensors_data[second]:
                    pairings.append((first, second))
                    break
    return pairings


def sensor_csv_name(sensor):
    first, *rest = sensor.split("_")
    return first + "".join(word.capitalize() for word in rest)


def analyze_per_device(sensors_data, ts_source, frame_num_source, half_gap_us, per_dir, lines):
    """Single-device checks for same-device sensor pairings and frame drops."""
    lines.append("\n========== Intra-device checks (same-device pairings, frame drops) ==========")
    pairings = derive_pairings(sensors_data)
    indices = sorted(set(index for streams in sensors_data.values() for index in streams))
    drop_rows = []
    files_written = 0

    for idx in indices:
        streams_by_name = {name: devices.get(idx) for name, devices in sensors_data.items()}
        streams = [s for s in streams_by_name.values() if s and s.frame_count]
        if not streams:
            continue
        sn = streams[0].sn

        fn_src = frame_num_source
        fn_note = ""
        if frame_num_source == "auto":
            fn_src = "hw" if all(s.hw_valid for s in streams) else "sw"
            if fn_src == "sw":
                fn_note = " (hwNum all -1)"
        elif frame_num_source == "hw" and not all(s.hw_valid for s in streams):
            lines.append("    dev%d(%s) WARN: --frame-num-source hw but hwNum all -1, drop detection unreliable" % (idx, sn))

        lines.append("")
        lines.append("    dev%d(%s)" % (idx, sn))
        lines.append("      frame num       : %s%s" % (fn_src.upper(), fn_note))
        lines.append("      streams         : " + ", ".join(
            "%s %d" % (name, s.frame_count)
            for name, s in sorted(streams_by_name.items()) if s))

        for first_name, second_name in pairings:
            first = streams_by_name.get(first_name)
            second = streams_by_name.get(second_name)
            if not first or not second or not first.frame_count or not second.frame_count:
                continue

            src, ts_note = resolve_per_device_ts(ts_source, [first, second])
            global_ok = first.is_ts_valid("global") and second.is_ts_valid("global")
            device_ok = first.is_ts_valid("device") and second.is_ts_valid("device")
            path = os.path.join(per_dir, "per_device_dev%d_%s_%s_%s.csv" %
                                (idx, sn, first_name, second_name))
            header = ["groupId", "diffGlobalUs", "diffDeviceUs"]
            for name in (first_name, second_name):
                prefix = sensor_csv_name(name)
                header.extend(prefix + suffix for suffix in ("SwNum", "HwNum", "SystemUs", "GlobalUs", "DeviceUs"))
            sink = CsvSink(path, header)
            global_diffs = MinMax()
            device_diffs = MinMax()

            def on_group(pair):
                first_frame, second_frame = pair
                global_diff = first_frame.global_ts - second_frame.global_ts
                device_diff = first_frame.device_ts - second_frame.device_ts
                global_diffs.add(global_diff)
                device_diffs.add(device_diff)
                sink.write([sink.rows,
                            global_diff if global_ok else "",
                            device_diff if device_ok else "",
                            first_frame.sw_frame_num, first_frame.hw_frame_num, first_frame.system_ts, first_frame.global_ts, first_frame.device_ts,
                            second_frame.sw_frame_num, second_frame.hw_frame_num, second_frame.system_ts, second_frame.global_ts, second_frame.device_ts])

            def on_fail(reader, frame):
                pass

            readers = [FrameReader(first, src).open(), FrameReader(second, src).open()]
            try:
                groups, failed = match_streaming(readers, half_gap_us, on_group, on_fail)
            finally:
                for reader in readers:
                    reader.close()
                sink.close()

            lines.append("      pairing %s/%s : %d pairs, %d unmatched, ts=%s%s" %
                         (first_name, second_name, groups, failed, src, ts_note))
            if not groups:
                continue
            if src == "global" and global_ok:
                lines.append("        global diff  : %d ~ %d us (%s - %s)" %
                             (global_diffs.lo, global_diffs.hi, first_name, second_name))
            elif src == "global":
                lines.append("        global diff  : n/a (globalUs invalid)")
            elif device_ok:
                lines.append("        device diff  : %d ~ %d us (%s - %s)" %
                             (device_diffs.lo, device_diffs.hi, first_name, second_name))
            lines.append("        CSV          : %s" % path)
            files_written += 1

        starts = []
        parts = []
        for label, s in sorted(streams_by_name.items()):
            if not s or not s.frame_count:
                continue
            drops = s.hw_drops if fn_src == "hw" else s.sw_drops
            if drops.missing:
                parts.append("%s %d (%s%%)" % (label, len(drops.missing), fmt_pct(len(drops.missing), drops.count + len(drops.missing), 2)))
            else:
                parts.append("%s 0" % label)
            if drops.first_num is not None and drops.first_num > 1:
                starts.append("%s at %sNum %d" % (label, "hw" if fn_src == "hw" else "sw", drops.first_num))
            for m in drops.missing:
                drop_rows.append((sn, sensor_csv_name(label), fn_src, m))
        if parts:
            lines.append("      dropped frames  : " + ", ".join(parts) + "  (positions in Drops CSV)")
        if starts:
            lines.append("      first csv row   : " + ", ".join(starts) + "  (earlier frames not captured, not counted as drops)")

    if drop_rows:
        sink = CsvSink(os.path.join(per_dir, "per_device_drops.csv"),
                       ["sn", "sensor", "frameNumSource", "missingFrameNum"])
        try:
            for r in drop_rows:
                sink.write(list(r))
        finally:
            sink.close()
        lines.append("    Drops CSV: %s (%d frames)" % (sink.path, len(drop_rows)))
        files_written += 1

    return files_written


# --------------------------------------------------------------------------- #
def main():
    parser = argparse.ArgumentParser(
        description="Multi-device sync timestamp CSV analyzer",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("data_dir", nargs="?", default=None,
                        help="Directory with sync_*_dev*_<SN>.csv (default: current directory)")
    parser.add_argument("--fps", type=float, default=DEFAULT_FRAME_RATE,
                        help="Frame rate; grouping tolerance = half frame (default: auto-detect from data)")
    parser.add_argument("--threshold", type=float, default=DEFAULT_TSP_RANGE_THRESHOLD,
                        help="Abnormal in-group range threshold in us (default %.0f)" % DEFAULT_TSP_RANGE_THRESHOLD)
    parser.add_argument("--ts-source", choices=["global", "device", "auto"],
                        default=DEFAULT_TIMESTAMP_SOURCE,
                        help="Time base: global/device/auto (default %s)" % DEFAULT_TIMESTAMP_SOURCE)
    parser.add_argument("--frame-num-source", choices=["hw", "sw", "auto"],
                        default=DEFAULT_FRAME_NUM_SOURCE,
                        help="Frame number source for drop detection: hw/sw/auto (default %s)" % DEFAULT_FRAME_NUM_SOURCE)
    parser.add_argument("--output", default=None,
                        help="Output directory base for CSVs (default: <data_dir>, writes analysis_multi_device/ and analysis_per_device/)")
    args = parser.parse_args()

    data_dir = os.path.abspath(args.data_dir) if args.data_dir else os.getcwd()
    if not os.path.isdir(data_dir):
        print("ERROR: directory does not exist: %s" % data_dir)
        return 1

    sensors_data, found, conflicts = discover_csv(data_dir)
    if found == 0:
        print("ERROR: no sync_*_dev*_<SN>.csv found under %s" % data_dir)
        return 1
    if conflicts:
        print("ERROR: a device index maps to conflicting stream identities; analyze one capture batch at a time:")
        for conflict in conflicts:
            print("  " + conflict)
        return 1

    threshold = args.threshold
    ts_source = args.ts_source

    fps = args.fps
    fps_note = ""
    if fps is None:
        fps = detect_fps(sensors_data)
        if fps is None:
            fps = 30.0
            fps_note = "  (auto-detect failed, too few frames, fallback to 30)"
        else:
            fps_note = "  (auto-detected from median frame interval)"
    if fps <= 0 or fps >= 1000:
        print("ERROR: invalid frameRate=%.1f" % fps)
        return 1

    half_gap_us = 1000000.0 / fps / 2.0
    base_out = args.output or data_dir
    out_dir = os.path.join(base_out, "analysis_multi_device")
    os.makedirs(out_dir, exist_ok=True)

    print("=" * 60)
    print("Multi-device sync CSV analysis")
    print("  Data dir   : %s" % data_dir)
    print("  Frame rate : %.2f fps%s" % (fps, fps_note))
    print("    - all common streams are grouped per device, then device groups are matched")
    print("      within half a frame interval (%.0f us); a wrong fps gives a wrong tolerance" % half_gap_us)
    print("  Threshold  : %.0f us" % threshold)
    print("    - a matched group whose max-min timestamp range reaches this value")
    print("      is counted as Abnormal")
    print("  Time base  : %s" % ts_source)
    print("    - timestamps used for matching; global = globalUs, device = deviceUs,")
    print("      auto = global when available, degrades to device otherwise")
    print("  Frame num  : %s" % args.frame_num_source)
    print("    - frame number used for drop detection; hw = hwNum, sw = swNum,")
    print("      auto = hw when available, degrades to sw otherwise (see 'frame num' per device)")
    print("=" * 60)

    lines = []
    analyze_multi_device_groups(sensors_data, ts_source, half_gap_us, threshold, lines, out_dir)

    per_dir = os.path.join(base_out, "analysis_per_device")
    analyze_per_device(sensors_data, ts_source, args.frame_num_source, half_gap_us, per_dir, lines)

    print("\n" + "\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
