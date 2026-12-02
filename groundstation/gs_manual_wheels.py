"""Comando manual e diagnóstico das rodas físicas."""

import math
import time

from PyQt5 import QtCore, QtWidgets

import gs_protocol as P


class ManualWheels(QtWidgets.QWidget):
    MODES = {0: "Parada", 1: "Falha", 10: "Em controlo", 11: "Timeout", 12: "Velocidade zero"}

    def __init__(self, send):
        super().__init__()
        self.send = send
        self.report = None
        self.report_at = 0.0
        self.command = None
        self.arm_seq = None
        self.arm_at = 0.0
        self.ack_at = 0.0
        self.next_update = 0.0
        self.seen_active = False

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 10, 0, 0)
        box = QtWidgets.QGroupBox("Comando manual")
        controls = QtWidgets.QHBoxLayout(box)
        self.axis = QtWidgets.QComboBox()
        self.axis.addItems(("Roda X", "Roda Y", "Roda Z"))
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(("Velocidade", "Binário"))
        self.value = QtWidgets.QDoubleSpinBox()
        self.value.setKeyboardTracking(False)
        self.value.setRange(0, 0)
        self.hold = QtWidgets.QPushButton("Manter premido para mover")
        self.status = QtWidgets.QLabel("A aguardar telemetria dos moteus")
        for control in (self.axis, self.mode, self.value, self.hold):
            controls.addWidget(control)
        controls.addWidget(self.status, 1)
        layout.addWidget(box)

        columns = ("Roda", "rpm", "N·m", "Posição (voltas)", "Corrente Q (A)", "Temperatura (°C)", "Tensão (V)", "Estado")
        self.table = QtWidgets.QTableWidget(3, len(columns))
        self.table.setHorizontalHeaderLabels(columns)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        for row, axis_name in enumerate("XYZ"):
            for col in range(len(columns)):
                self.table.setItem(row, col, QtWidgets.QTableWidgetItem(axis_name if col == 0 else "—"))
        layout.addWidget(self.table, 1)

        self.axis.currentIndexChanged.connect(self._selection_changed)
        self.mode.currentIndexChanged.connect(self._selection_changed)
        self.value.valueChanged.connect(self._refresh_button)
        self.hold.pressed.connect(self._arm)
        self.hold.released.connect(self.stop)
        self._selection_changed()

    @staticmethod
    def _format(value, digits):
        return f"{value:.{digits}f}" if math.isfinite(value) else "—"

    def _refresh_button(self):
        if self.command is not None:
            return
        report = self.report
        wheel = report.wheels[self.axis.currentIndex()] if report else None
        self.hold.setEnabled(bool(report and not report.active and wheel.flags & 1 and
                                  wheel.mode == 0 and self.value.value() != 0.0))

    def _set_range(self):
        torque = self.mode.currentIndex() == 1
        limit = (self.report.max_torque if torque else self.report.max_rpm) if self.report else 0
        self.value.setDecimals(3 if torque else 0)
        self.value.setRange(-limit, limit)
        self.value.setSingleStep(.005 if torque else 5)
        self.value.setSuffix(" N·m" if torque else " rpm")

    def _selection_changed(self):
        self.stop()
        self.value.setValue(0)
        self._set_range()
        self._refresh_button()

    def on_report(self, report, now):
        first_report = self.report is None
        if self.report is None or (self.report.max_rpm, self.report.max_torque) != (report.max_rpm, report.max_torque):
            self.report = report
            self._set_range()
        self.report = report
        self.report_at = now
        if first_report:
            self.status.setText("Seleciona uma roda e introduz uma referência")
        for row, wheel in enumerate(report.wheels):
            mode = self.MODES.get(wheel.mode, str(wheel.mode))
            state = f"Código {wheel.fault} · {mode}" if wheel.fault else mode
            values = (
                self._format(wheel.rpm, 1), self._format(wheel.torque, 3),
                self._format(wheel.position, 3), self._format(wheel.iq, 2),
                self._format(wheel.temp, 0), self._format(wheel.volts, 1), state,
            ) if wheel.flags & 2 else ("—",) * 6 + ("Sem dados CAN",)
            for col, value in enumerate(values, 1):
                item = self.table.item(row, col)
                if item.text() != value:
                    item.setText(value)
        if self.command and report.active:
            self.seen_active = True
        self._refresh_button()

    def _arm(self):
        if self.report is None or time.monotonic() - self.report_at > .6:
            return
        axis = self.axis.currentIndex()
        mode = self.mode.currentIndex()
        value = self.value.value()
        wheel = self.report.wheels[axis]
        if self.report.active or not wheel.flags & 1 or wheel.mode != 0 or value == 0.0:
            return
        self.arm_seq = self.send(P.tc_manual_wheel_arm, axis, mode)
        if self.arm_seq is None:
            return
        self.arm_at = time.monotonic()
        self.ack_at = 0.0
        self.seen_active = False
        self.command = (axis, mode, value)
        self.status.setText("A aguardar confirmação do CubeSat")
        for control in (self.axis, self.mode, self.value):
            control.setEnabled(False)

    def on_ack(self, sequence, status, now):
        if self.command is None:
            return
        if self.arm_seq == sequence:
            self.arm_seq = None
            if status:
                self.stop("Comando recusado. Confirma IDLE e a roda parada.")
            else:
                self.ack_at = now
                self.next_update = now
                self.status.setText("Comando manual ativo")
        elif self.ack_at and status:
            self.stop("O CubeSat recusou a atualização")

    def tick(self, now):
        if self.report is not None and now - self.report_at > .6:
            self.report = None
            self.stop("Sem telemetria de rodas")
            for row in range(3):
                for col in range(1, self.table.columnCount()):
                    self.table.item(row, col).setText("—")
            self._refresh_button()
        if self.command is None:
            return
        if not self.hold.isDown():
            self.stop()
        elif self.arm_seq is not None and now - self.arm_at > .4:
            self.stop("Sem confirmação do CubeSat")
        elif self.ack_at:
            wheel = self.report.wheels[self.command[0]]
            if not wheel.flags & 1 or (not self.report.active and (self.seen_active or now - self.ack_at > .35)):
                self.stop("O CubeSat terminou o comando manual")
            elif now >= self.next_update:
                if self.send(P.tc_manual_wheel_update, *self.command) is None:
                    self.stop("Sem ligação ao CubeSat")
                self.next_update = now + .12

    def stop(self, message=None, *, send_idle=True):
        was_commanding = self.command is not None
        self.command = None
        self.arm_seq = None
        self.ack_at = 0.0
        self.seen_active = False
        for control in (self.axis, self.mode, self.value):
            control.setEnabled(True)
        if was_commanding and send_idle:
            self.send(P.tc_mode, 1)
        if was_commanding or message:
            self.status.setText(message or "Paragem pedida")
        self._refresh_button()
