"use strict";

const $ = selector => document.querySelector(selector);
const axes = ["X", "Y", "Z"];
const modes = ["Velocidade", "Binário"];
const numbers = (value, digits, unit) => Number.isFinite(value)
    ? value.toLocaleString("pt-PT", { minimumFractionDigits: digits, maximumFractionDigits: digits }) + unit
    : "—";
const moteusModes = { 1: "Falha", 10: "Em controlo", 11: "Timeout", 12: "Velocidade zero", 15: "Travão" };
let status = null;
let limits = [120, 0.1];
let command = null;
let notice = "";
let stopRequest = null;

function randomToken() {
    return Array.from(crypto.getRandomValues(new Uint8Array(16)),
        byte => byte.toString(16).padStart(2, "0")).join("");
}

async function post(path, body) {
    const response = await fetch(path, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
        keepalive: path === "/api/stop",
        signal: AbortSignal.timeout(800),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || "Comando sem confirmação.");
}

function selectMode(card, mode) {
    if (command || card.mode === mode) return;
    card.mode = mode;
    card.value = 0;
    updateInputs(card);
    render();
}

function updateInputs(card) {
    const max = limits[card.mode];
    card.value = Number(Math.max(-max, Math.min(max, card.value)).toFixed(card.mode ? 3 : 0));
    for (const input of [card.slider, card.valueBox]) {
        input.min = -max;
        input.max = max;
        input.step = card.mode ? 0.001 : 1;
        input.value = card.value;
    }
    card.unit.textContent = card.mode ? "N·m" : "rpm";
    for (const button of card.selectors) {
        const selected = Number(button.dataset.mode) === card.mode;
        button.classList.toggle("on", selected);
        button.setAttribute("aria-pressed", String(selected));
    }
}

function setValue(card, value) {
    if (document.hidden || stopRequest || (command ? command.card !== card : !status?.ready)) {
        updateInputs(card);
        return;
    }
    card.value = Number.isFinite(value) ? value : 0;
    updateInputs(card);
    if (card.value === 0) stop();
    else if (!command) start(card);
}

function stop(emergency = false) {
    const session = command;
    if (!session && !emergency) return;
    command = null;
    if (session) {
        clearTimeout(session.timer);
        session.card.value = 0;
        updateInputs(session.card);
    }
    const request = { sent: false };
    stopRequest = request;
    notice = "";
    render();
    post("/api/stop", { token: session?.token || randomToken(), emergency }).then(() => {
        request.sent = true;
    }).catch(() => {
        request.sent = true;
        request.failed = true;
        if (stopRequest === request) render();
    });
}

async function renew(session) {
    if (command !== session) return;
    try {
        await post("/api/renew", { token: session.token, value: session.card.value });
        if (command === session) session.timer = setTimeout(() => renew(session), 82);
    } catch (error) {
        if (command === session) {
            stop();
            notice = error.message;
            render();
        }
    }
}

async function start(card) {
    const session = { token: randomToken(), card };
    command = session;
    notice = "";
    render();
    try {
        await post("/api/start", {
            token: session.token, axis: card.axis, mode: card.mode, value: card.value,
        });
        if (command === session) renew(session);
    } catch (error) {
        if (command === session) {
            stop();
            notice = error.message;
            render();
        }
    }
}

function render() {
    const online = Boolean(status?.online);
    $("#link").textContent = online ? `Hotspot · ${status.host}` : "Sem telemetria do CubeSat";
    $("#link").className = online ? "chip ok" : "chip bad";
    $("#mode").textContent = `Modo ${online ? status.mode : "—"}`;
    $("#battery").textContent = `Bateria ${numbers(status?.battery, 1, " V")}`;
    const count = online ? axes.filter((_, i) => status.can & (1 << i)).length : null;
    $("#can").textContent = count === null ? "CAN —" : `CAN · ${count}/3`;
    $("#limits").textContent = online
        ? `±${numbers(limits[0], 0, " rpm")} · ±${numbers(limits[1], 2, " N·m")}`
        : "A aguardar limites do firmware";
    const armed = command && status?.held?.token === command.token && status.held.armed;
    const activeAxis = command && axes[command.card.axis];
    let feedback = notice || status?.reason || (status?.ready ? "Pronto para controlo manual."
        : online ? "A aguardar IDLE com as rodas e o cubo parados." : "A aguardar telemetria.");
    if (stopRequest) {
        feedback = stopRequest.failed ? "Sem resposta ao STOP. A aguardar telemetria."
            : notice || "A aguardar confirmação de paragem.";
    }
    if (command) feedback = armed ? `Roda ${activeAxis} em controlo manual` : `A armar roda ${activeAxis}…`;
    $("#feedback").textContent = feedback;

    for (const card of cards) {
        const wheel = status?.wheels?.[card.axis];
        const selected = command?.card === card;
        card.el.dataset.active = String(selected && armed);
        for (const el of card.controls) el.disabled = Boolean(stopRequest || (command ? !selected : !status?.ready));
        for (const button of card.selectors) button.disabled = Boolean(command);
        const reading = {
            rpm: numbers(wheel?.rpm, 1, " rpm"), torque: numbers(wheel?.torque, 3, " N·m"),
            iq: numbers(wheel?.iq, 2, " A"), volts: numbers(wheel?.volts, 1, " V"),
            temp: numbers(wheel?.temp, 0, " °C"),
            drive: !wheel ? "—" : wheel.flags !== 3 || wheel.mode === 1 ? `Falha ${wheel.fault || ""}`.trim()
                : wheel.mode === 0 ? (Math.abs(wheel.rpm) >= 1.5 ? "Roda livre" : "Parada")
                : moteusModes[wheel.mode] || `Modo ${wheel.mode}`,
        };
        for (const [key, element] of Object.entries(card.readings)) element.textContent = reading[key];
        $(`[data-att="${card.axis}"]`).textContent = numbers(status?.attitude?.[card.axis], 1, "°");
    }
}

const cards = axes.map((axis, i) => {
    const el = $("#wheel-card").content.firstElementChild.cloneNode(true);
    el.style.setProperty("--axis", `var(--${axis.toLowerCase()})`);
    el.querySelector("[data-axis]").textContent = `Roda ${axis}`;
    const card = {
        axis: i, mode: 0, value: 0, el,
        slider: el.querySelector('input[type="range"]'),
        valueBox: el.querySelector('input[type="number"]'),
        unit: el.querySelector("[data-unit]"),
        selectors: el.querySelectorAll("[data-mode]"),
        controls: el.querySelectorAll("input, [data-adjust]"),
        readings: Object.fromEntries(Array.from(el.querySelectorAll("[data-read]"),
            read => [read.dataset.read, read])),
    };
    card.slider.setAttribute("aria-label", `Ajuste da roda ${axis}`);
    card.valueBox.setAttribute("aria-label", `Valor para a roda ${axis}`);
    el.querySelector(".seg").setAttribute("aria-label", `Modo da roda ${axis}`);
    for (const button of card.selectors) button.onclick = () => selectMode(card, Number(button.dataset.mode));
    card.slider.oninput = () => setValue(card, card.slider.valueAsNumber);
    card.valueBox.onchange = () => setValue(card, card.valueBox.valueAsNumber);
    for (const button of el.querySelectorAll("[data-adjust]")) {
        button.onclick = () => setValue(card, Number(button.dataset.adjust)
            ? card.value + Number(button.dataset.adjust) * limits[card.mode] / 10 : 0);
    }
    updateInputs(card);
    $("#wheels").append(el);
    return card;
});

async function poll() {
    const sentStop = stopRequest?.sent ? stopRequest : null;
    try {
        const response = await fetch("/api/status", { cache: "no-store", signal: AbortSignal.timeout(800) });
        if (!response.ok) throw new Error("Status indisponível");
        status = await response.json();
        if (status.limits && status.limits.some((value, i) => value !== limits[i])) {
            limits = status.limits;
            cards.forEach(updateInputs);
        }
        if (sentStop && sentStop === stopRequest && status.ready) {
            stopRequest = null;
            notice = notice || "Paragem confirmada pela telemetria.";
        }
        if (!status.online && command) stop();
    } catch {
        status = null;
        if (command) stop();
    }
    render();
    setTimeout(poll, 170);
}

$("#stop").onclick = () => stop(true);
window.addEventListener("keydown", event => {
    if (event.key === "Escape" && !event.repeat) stop(true);
});
window.addEventListener("pagehide", () => stop());
document.addEventListener("visibilitychange", () => {
    if (document.hidden) stop();
});
render();
poll();
