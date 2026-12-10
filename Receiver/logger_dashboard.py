import csv
import queue
import threading
from datetime import datetime
from pathlib import Path

import serial
import streamlit as st
from serial.tools import list_ports


CSV_COLUMNS = [
    "Timestamp_Rx",
    "Seq_Num",
    "Temp",
    "Hum",
    "Message",
    "RSSI_dBm",
    "Ambient_RSSI_dBm",
    "SNR_Estimate_dB",
    "PDR_Percent",
    "PLR_Percent",
    "Throughput_bps",
    "Jitter_ms",
    "Packet_Status",
]
PACKET_SEQUENCE_MODULUS = 1 << 32


class SerialLogger(threading.Thread):
    def __init__(self, port, baud_rate, output_path):
        super().__init__(daemon=True)
        self.port = port
        self.baud_rate = baud_rate
        self.output_path = Path(output_path)
        self.stop_requested = threading.Event()
        self.events = queue.Queue()

    def stop(self):
        self.stop_requested.set()

    def run(self):
        previous_sequence = None
        try:
            with serial.Serial(self.port, self.baud_rate, timeout=1) as connection:
                self.events.put(("status", f"Terhubung ke {self.port}"))
                self.output_path.parent.mkdir(parents=True, exist_ok=True)
                needs_header = (
                    not self.output_path.exists() or self.output_path.stat().st_size == 0
                )

                with self.output_path.open("a", newline="", encoding="utf-8") as csv_file:
                    writer = csv.DictWriter(csv_file, fieldnames=CSV_COLUMNS)
                    if needs_header:
                        writer.writeheader()

                    while not self.stop_requested.is_set():
                        raw_line = connection.readline()
                        if not raw_line:
                            continue

                        try:
                            line = raw_line.decode("utf-8").strip()
                            if not line or line.startswith("#"):
                                continue
                            record = next(csv.reader([line]))
                            if len(record) not in (6, 12):
                                raise ValueError("paket harus berisi 6 atau 12 kolom")

                            sequence = int(record[0])
                            temperature = float(record[2])
                            humidity = float(record[3])
                            rssi = None if record[5] == "NA" else int(record[5])
                            metrics = record[6:11] if len(record) == 12 else ["NA"] * 5
                            ambient_rssi = (
                                None if metrics[0] == "NA" else int(metrics[0])
                            )
                            snr_estimate = (
                                None if metrics[1] == "NA" else float(metrics[1])
                            )
                            pdr = None if metrics[2] == "NA" else float(metrics[2])
                            plr = None if metrics[3] == "NA" else float(metrics[3])
                            throughput = None if metrics[4] == "NA" else float(metrics[4])
                            jitter = (
                                None
                                if len(record) == 6 or record[11] == "NA"
                                else float(record[11])
                            )
                        except (UnicodeDecodeError, csv.Error, ValueError, StopIteration):
                            self.events.put(("invalid", None))
                            continue

                        if previous_sequence is None:
                            packet_status = "OK"
                        else:
                            sequence_delta = (sequence - previous_sequence) % PACKET_SEQUENCE_MODULUS
                            if sequence_delta == 1:
                                packet_status = "OK"
                            elif sequence_delta == 0:
                                packet_status = "DUPLICATE"
                            elif sequence_delta < PACKET_SEQUENCE_MODULUS // 2:
                                packet_status = f"LOST:{sequence_delta - 1}"
                            else:
                                packet_status = "OUT_OF_ORDER"
                        previous_sequence = sequence

                        row = {
                            "Timestamp_Rx": datetime.now().astimezone().isoformat(timespec="seconds"),
                            "Seq_Num": sequence,
                            "Temp": temperature,
                            "Hum": humidity,
                            "Message": record[4],
                            "RSSI_dBm": rssi,
                            "Ambient_RSSI_dBm": ambient_rssi,
                            "SNR_Estimate_dB": snr_estimate,
                            "PDR_Percent": pdr,
                            "PLR_Percent": plr,
                            "Throughput_bps": throughput,
                            "Jitter_ms": jitter,
                            "Packet_Status": packet_status,
                        }
                        writer.writerow(row)
                        csv_file.flush()
                        self.events.put(("packet", row))
        except (OSError, serial.SerialException) as error:
            self.events.put(("error", str(error)))


st.set_page_config(page_title="LoRa Telemetry Logger", layout="wide")
st.title("LoRa Telemetry")

if "logger" not in st.session_state:
    st.session_state.logger = None
if "rows" not in st.session_state:
    st.session_state.rows = []
if "packet_count" not in st.session_state:
    st.session_state.packet_count = 0
if "lost_count" not in st.session_state:
    st.session_state.lost_count = 0
if "invalid_count" not in st.session_state:
    st.session_state.invalid_count = 0
if "connection_status" not in st.session_state:
    st.session_state.connection_status = "Belum terhubung"

logger = st.session_state.logger
is_running = logger is not None and logger.is_alive()

with st.sidebar:
    st.subheader("Koneksi serial")
    available_ports = [port.device for port in list_ports.comports()]
    selected_port = st.selectbox(
        "Port receiver",
        available_ports,
        index=None,
        placeholder="Pilih port COM",
    )
    manual_port = st.text_input("Atau isi port manual", disabled=is_running)
    port = manual_port.strip() or selected_port
    baud_rate = st.number_input("Baud USB receiver", min_value=1200, max_value=921600,
                                value=115200, step=1200, disabled=is_running)
    output_path = st.text_input("File CSV", value="dataset_pengujian.csv", disabled=is_running)

    if st.button("Mulai logging", type="primary", disabled=is_running or not port):
        st.session_state.logger = SerialLogger(port, int(baud_rate), output_path)
        st.session_state.logger.start()
        st.rerun()

    if st.button("Hentikan logging", disabled=not is_running):
        logger.stop()
        st.session_state.connection_status = "Menghentikan logging"
        st.rerun()


@st.fragment(run_every=1)
def live_dashboard():
    active_logger = st.session_state.logger
    if active_logger is not None:
        while True:
            try:
                event_type, value = active_logger.events.get_nowait()
            except queue.Empty:
                break

            if event_type == "status":
                st.session_state.connection_status = value
            elif event_type == "error":
                st.session_state.connection_status = f"Error: {value}"
            elif event_type == "invalid":
                st.session_state.invalid_count += 1
            elif event_type == "packet":
                st.session_state.packet_count += 1
                if value["Packet_Status"].startswith("LOST:"):
                    st.session_state.lost_count += int(value["Packet_Status"].split(":")[1])
                st.session_state.rows.append(value)
                st.session_state.rows = st.session_state.rows[-500:]

        if not active_logger.is_alive() and st.session_state.connection_status.startswith("Terhubung"):
            st.session_state.connection_status = "Logging berhenti"

    latest = st.session_state.rows[-1] if st.session_state.rows else {}
    metric_columns = st.columns(7)
    metric_columns[0].metric("Paket diterima", st.session_state.packet_count)
    metric_columns[1].metric("Paket hilang", st.session_state.lost_count)
    metric_columns[2].metric("RSSI terakhir", f"{latest['RSSI_dBm']} dBm" if latest.get("RSSI_dBm") is not None else "- dBm")
    metric_columns[3].metric("PDR", f"{latest['PDR_Percent']:.2f}%" if latest.get("PDR_Percent") is not None else "-")
    metric_columns[4].metric("PLR", f"{latest['PLR_Percent']:.2f}%" if latest.get("PLR_Percent") is not None else "-")
    metric_columns[5].metric("Throughput", f"{latest['Throughput_bps']:.2f} bps" if latest.get("Throughput_bps") is not None else "-")
    metric_columns[6].metric("Jitter", f"{latest['Jitter_ms']:.2f} ms" if latest.get("Jitter_ms") is not None else "-")
    st.caption(f"Status koneksi: {st.session_state.connection_status}")

    rssi_rows = [row for row in st.session_state.rows if row["RSSI_dBm"] is not None]
    if rssi_rows:
        st.subheader("RSSI")
        st.line_chart({"RSSI (dBm)": [row["RSSI_dBm"] for row in rssi_rows]})

    if st.session_state.rows:
        st.subheader("Paket terbaru")
        st.dataframe(list(reversed(st.session_state.rows[-20:])), use_container_width=True)

    st.caption(f"Baris serial tidak valid: {st.session_state.invalid_count}")


live_dashboard()