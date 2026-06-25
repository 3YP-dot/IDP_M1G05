#ifndef CONTROL_PAGE_H
#define CONTROL_PAGE_H

#include <Arduino.h>

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">

    <meta
        name="viewport"
        content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no"
    >

    <meta name="theme-color" content="#080d16">
    <title>SAR Robot Control</title>

    <style>
        :root {
            --background: #080d16;
            --background-accent: #101b2c;
            --panel: rgba(18, 26, 40, 0.94);
            --panel-secondary: #1b2638;
            --panel-hover: #223149;
            --border: #2b3a52;

            --text: #f5f8fc;
            --muted: #9eabc0;

            --blue: #2f80ed;
            --blue-light: #4a95f7;
            --blue-dark: #1859ad;

            --red: #eb5757;
            --red-light: #ff6f6f;
            --red-dark: #a92f2f;

            --purple: #9b51e0;
            --purple-light: #ad67ec;
            --purple-dark: #63309b;

            --green: #6fcf97;
            --yellow: #f2c94c;

            --shadow: 0 18px 45px rgba(0, 0, 0, 0.32);
        }

        * {
            box-sizing: border-box;
            -webkit-tap-highlight-color: transparent;
        }

        html {
            min-height: 100%;
            background: var(--background);
        }

        body {
            min-height: 100vh;
            margin: 0;

            padding:
                max(18px, env(safe-area-inset-top))
                max(14px, env(safe-area-inset-right))
                max(24px, env(safe-area-inset-bottom))
                max(14px, env(safe-area-inset-left));

            color: var(--text);

            background:
                radial-gradient(
                    circle at top,
                    rgba(47, 128, 237, 0.18),
                    transparent 32%
                ),
                linear-gradient(
                    180deg,
                    var(--background-accent),
                    var(--background) 45%
                );

            font-family:
                Inter,
                system-ui,
                -apple-system,
                BlinkMacSystemFont,
                "Segoe UI",
                Arial,
                sans-serif;

            overscroll-behavior: none;
        }

        button {
            font: inherit;
        }

        .app {
            width: min(100%, 760px);
            margin: 0 auto;
        }

        .header {
            margin-bottom: 18px;
            text-align: center;
        }

        .header h1 {
            margin: 0;
            font-size: clamp(28px, 7vw, 42px);
            letter-spacing: -0.04em;
        }

        .subtitle {
            margin: 7px 0 0;
            color: var(--muted);
            font-size: 14px;
        }

        .connection {
            display: inline-flex;
            align-items: center;
            gap: 9px;

            margin-top: 14px;
            padding: 8px 13px;

            border: 1px solid var(--border);
            border-radius: 999px;

            color: var(--yellow);
            background: rgba(17, 25, 39, 0.9);

            font-size: 13px;
            font-weight: 700;
        }

        .connection-dot {
            width: 10px;
            height: 10px;
            border-radius: 50%;
            background: currentColor;
            box-shadow: 0 0 12px currentColor;
        }

        .connection.online {
            color: var(--green);
        }

        .connection.offline {
            color: var(--red);
        }

        .panel {
            padding: clamp(15px, 4vw, 24px);

            border: 1px solid var(--border);
            border-radius: 23px;

            background: var(--panel);
            box-shadow: var(--shadow);

            backdrop-filter: blur(12px);
        }

        .control-panel {
            margin-bottom: 20px;
        }

        .direction-pad {
            display: grid;
            grid-template-columns: repeat(3, minmax(0, 1fr));
            grid-template-rows: repeat(3, auto);
            gap: clamp(8px, 2vw, 13px);

            width: min(100%, 590px);
            margin: 0 auto;
        }

        .button {
            position: relative;

            min-height: 82px;
            padding: 10px 8px;

            border: none;
            border-radius: 18px;

            color: #ffffff;
            background: var(--blue);

            font-size: clamp(15px, 4vw, 20px);
            font-weight: 800;
            line-height: 1.1;

            cursor: pointer;
            user-select: none;
            touch-action: none;

            box-shadow:
                0 7px 0 var(--blue-dark),
                0 12px 20px rgba(0, 0, 0, 0.24);

            transition:
                transform 100ms ease,
                background 100ms ease,
                box-shadow 100ms ease;
        }

        .button:hover {
            background: var(--blue-light);
        }

        .button:active,
        .button.active {
            transform: translateY(6px);

            box-shadow:
                0 1px 0 var(--blue-dark),
                0 5px 9px rgba(0, 0, 0, 0.22);
        }

        .button:focus-visible {
            outline: 3px solid rgba(111, 207, 151, 0.9);
            outline-offset: 4px;
        }

        .button:disabled {
            opacity: 0.55;
            cursor: not-allowed;
        }

        /*
         * All button icons are drawn with CSS.
         * No Unicode arrow characters are required, so the ESP32 source,
         * compiler, and phone browser cannot corrupt the symbols.
         */
        .button-icon {
            display: block;
            position: relative;
            width: 30px;
            height: 30px;
            margin: 0 auto 6px;
            line-height: 1;
        }

        /* Straight movement arrows */
        .button-icon.arrow::before {
            content: "";
            position: absolute;
            left: 50%;
            top: 50%;
            width: 0;
            height: 0;
            transform: translate(-50%, -50%);
            border-style: solid;
        }

        .button-icon.arrow-up::before {
            border-width: 0 11px 17px 11px;
            border-color: transparent transparent #ffffff transparent;
        }

        .button-icon.arrow-down::before {
            border-width: 17px 11px 0 11px;
            border-color: #ffffff transparent transparent transparent;
        }

        .button-icon.arrow-left::before {
            border-width: 11px 17px 11px 0;
            border-color: transparent #ffffff transparent transparent;
        }

        .button-icon.arrow-right::before {
            border-width: 11px 0 11px 17px;
            border-color: transparent transparent transparent #ffffff;
        }

        /* Stop square */
        .button-icon.stop-icon::before {
            content: "";
            position: absolute;
            left: 50%;
            top: 50%;
            width: 17px;
            height: 17px;
            border-radius: 3px;
            background: #ffffff;
            transform: translate(-50%, -50%);
        }

        /* Curved 90-degree turn arrows */
        .button-icon.turn-icon {
            width: 36px;
            height: 30px;
        }

        .button-icon.turn-icon::before {
            content: "";
            position: absolute;
            top: 4px;
            width: 22px;
            height: 18px;
            border-top: 4px solid #ffffff;
        }

        .button-icon.turn-left::before {
            left: 8px;
            border-left: 4px solid #ffffff;
            border-radius: 14px 0 0 0;
        }

        .button-icon.turn-right::before {
            right: 8px;
            border-right: 4px solid #ffffff;
            border-radius: 0 14px 0 0;
        }

        .button-icon.turn-icon::after {
            content: "";
            position: absolute;
            top: 16px;
            width: 0;
            height: 0;
            border-style: solid;
        }

        .button-icon.turn-left::after {
            left: 1px;
            border-width: 7px 9px 7px 0;
            border-color: transparent #ffffff transparent transparent;
        }

        .button-icon.turn-right::after {
            right: 1px;
            border-width: 7px 0 7px 9px;
            border-color: transparent transparent transparent #ffffff;
        }

        .forward {
            grid-column: 2;
            grid-row: 1;
        }

        .left {
            grid-column: 1;
            grid-row: 2;
        }

        .stop {
            grid-column: 2;
            grid-row: 2;

            background: var(--red);

            box-shadow:
                0 7px 0 var(--red-dark),
                0 12px 20px rgba(0, 0, 0, 0.24);
        }

        .stop:hover {
            background: var(--red-light);
        }

        .stop:active {
            box-shadow:
                0 1px 0 var(--red-dark),
                0 5px 9px rgba(0, 0, 0, 0.22);
        }

        .right {
            grid-column: 3;
            grid-row: 2;
        }

        .backward {
            grid-column: 2;
            grid-row: 3;
        }

        .status-box {
            display: flex;
            align-items: center;
            gap: 11px;

            margin-top: 22px;
            padding: 14px 16px;

            border: 1px solid var(--border);
            border-radius: 15px;

            background: var(--panel-secondary);
        }

        .status-title {
            flex: 0 0 auto;
            color: var(--muted);
            font-size: 14px;
            font-weight: 800;
            text-transform: uppercase;
        }

        #status {
            min-width: 0;
            color: var(--green);
            font-size: 16px;
            font-weight: 800;
            overflow-wrap: anywhere;
        }

        #status.busy {
            color: var(--yellow);
        }

        #status.error {
            color: var(--red);
        }

        .keyboard-help {
            margin: 16px 0 0;
            color: var(--muted);
            font-size: 12px;
            line-height: 1.6;
            text-align: center;
        }

        kbd {
            display: inline-block;
            min-width: 24px;
            margin: 1px 0;
            padding: 2px 6px;

            border: 1px solid #43516a;
            border-bottom-width: 3px;
            border-radius: 6px;

            color: var(--text);
            background: #263248;

            font: inherit;
            font-size: 11px;
            font-weight: 800;
            text-align: center;
        }

        .telemetry-heading {
            display: flex;
            align-items: center;
            justify-content: space-between;
            gap: 12px;

            margin-bottom: 17px;
        }

        .telemetry-heading h2 {
            margin: 0;
            font-size: clamp(21px, 5vw, 28px);
        }

        .last-update {
            color: var(--muted);
            font-size: 12px;
            white-space: nowrap;
        }

        .telemetry-grid {
            display: grid;
            grid-template-columns: repeat(2, minmax(0, 1fr));
            gap: 11px;
        }

        .telemetry-card {
            min-width: 0;
            padding: 15px;

            border: 1px solid var(--border);
            border-radius: 16px;

            background: var(--panel-secondary);

            transition:
                background 130ms ease,
                border-color 130ms ease;
        }

        .telemetry-card:hover {
            background: var(--panel-hover);
            border-color: #3b4f70;
        }

        .telemetry-card.wide {
            grid-column: 1 / -1;
        }

        .telemetry-label {
            display: block;
            margin-bottom: 7px;

            color: var(--muted);
            font-size: 12px;
            font-weight: 800;
            letter-spacing: 0.045em;
            text-transform: uppercase;
        }

        .telemetry-value {
            color: var(--green);
            font-size: clamp(19px, 5vw, 26px);
            font-weight: 850;
            line-height: 1.2;
            overflow-wrap: anywhere;
        }

        .telemetry-unit {
            color: var(--muted);
            font-size: 0.63em;
            font-weight: 700;
        }

        .reset-button {
            display: block;
            width: min(100%, 280px);
            min-height: 55px;
            margin: 18px auto 0;

            background: var(--purple);

            box-shadow:
                0 6px 0 var(--purple-dark),
                0 11px 18px rgba(0, 0, 0, 0.22);
        }

        .reset-button:hover {
            background: var(--purple-light);
        }

        .reset-button:active {
            box-shadow:
                0 1px 0 var(--purple-dark),
                0 4px 8px rgba(0, 0, 0, 0.2);
        }

        @media (max-width: 500px) {
            body {
                padding-left: 11px;
                padding-right: 11px;
            }

            .panel {
                border-radius: 19px;
            }

            .direction-pad {
                gap: 8px;
            }

            .button {
                min-height: 73px;
                padding: 8px 4px;
                border-radius: 15px;
            }

            .button-icon {
                font-size: 22px;
            }

            .telemetry-grid {
                gap: 8px;
            }

            .telemetry-card {
                padding: 12px 10px;
                border-radius: 13px;
            }
        }

        @media (max-width: 340px) {
            .button {
                min-height: 68px;
                font-size: 13px;
            }

            .telemetry-grid {
                grid-template-columns: 1fr;
            }

            .telemetry-card.wide {
                grid-column: auto;
            }

            .telemetry-heading {
                align-items: flex-start;
                flex-direction: column;
            }
        }

        @media (prefers-reduced-motion: reduce) {
            *,
            *::before,
            *::after {
                transition: none !important;
                animation: none !important;
            }
        }


        .turn-actions {
            display: grid;
            grid-template-columns: repeat(2, minmax(0, 1fr));
            gap: 12px;

            width: min(100%, 590px);
            margin: 18px auto 0;
        }

        .turn90-button {
            background: var(--purple);

            box-shadow:
                0 7px 0 var(--purple-dark),
                0 12px 20px rgba(0, 0, 0, 0.24);
        }

        .turn90-button:hover {
            background: var(--purple-light);
        }

        .turn90-button:active,
        .turn90-button.active {
            box-shadow:
                0 1px 0 var(--purple-dark),
                0 5px 9px rgba(0, 0, 0, 0.22);
        }

        @media (max-width: 420px) {
            .turn-actions {
                grid-template-columns: 1fr;
            }
        }

    </style>
</head>

<body>
    <main class="app">
        <header class="header">
            <h1>SAR Robot Control</h1>

            <p class="subtitle">
                Search and rescue mobile control station
            </p>

            <div
                id="connection"
                class="connection"
                role="status"
                aria-live="polite"
            >
                <span class="connection-dot" aria-hidden="true"></span>
                <span id="connectionText">Checking connection</span>
            </div>
        </header>

        <section
            class="panel control-panel"
            aria-label="Robot movement controls"
        >
            <div class="direction-pad">
                <button
                    class="button movement-button forward"
                    type="button"
                    data-command="forward"
                    aria-label="Move robot forward"
                >
                    <span class="button-icon arrow arrow-up" aria-hidden="true"></span>
                    Forward
                </button>

                <button
                    class="button movement-button left"
                    type="button"
                    data-command="left"
                    aria-label="Turn robot left"
                >
                    <span class="button-icon arrow arrow-left" aria-hidden="true"></span>
                    Left
                </button>

                <button
                    id="stopButton"
                    class="button stop"
                    type="button"
                    aria-label="Stop robot immediately"
                >
                    <span class="button-icon stop-icon" aria-hidden="true"></span>
                    STOP
                </button>

                <button
                    class="button movement-button right"
                    type="button"
                    data-command="right"
                    aria-label="Turn robot right"
                >
                    <span class="button-icon arrow arrow-right" aria-hidden="true"></span>
                    Right
                </button>

                <button
                    class="button movement-button backward"
                    type="button"
                    data-command="backward"
                    aria-label="Move robot backward"
                >
                    <span class="button-icon arrow arrow-down" aria-hidden="true"></span>
                    Backward
                </button>
            </div>

            <div class="turn-actions">
                <button
                    id="left90Button"
                    class="button turn90-button"
                    type="button"
                    aria-label="Turn robot left by 90 degrees"
                >
                    <span class="button-icon turn-icon turn-left" aria-hidden="true"></span>
                    Left 90&deg;
                </button>

                <button
                    id="right90Button"
                    class="button turn90-button"
                    type="button"
                    aria-label="Turn robot right by 90 degrees"
                >
                    <span class="button-icon turn-icon turn-right" aria-hidden="true"></span>
                    Right 90&deg;
                </button>
            </div>

            <div class="status-box">
                <span class="status-title">Status</span>

                <span
                    id="status"
                    role="status"
                    aria-live="polite"
                >
                    Ready
                </span>
            </div>

            <p class="keyboard-help">
                Keyboard:
                <kbd>W</kbd>/<kbd>UP</kbd> forward,
                <kbd>S</kbd>/<kbd>DOWN</kbd> backward,
                <kbd>A</kbd>/<kbd>LEFT</kbd> left,
                <kbd>D</kbd>/<kbd>RIGHT</kbd> right,
                <kbd>Space</kbd> stop
            </p>
        </section>

        <section
            class="panel"
            aria-labelledby="telemetryTitle"
        >
            <div class="telemetry-heading">
                <h2 id="telemetryTitle">Encoder Telemetry</h2>

                <span
                    id="lastUpdate"
                    class="last-update"
                >
                    Waiting for data
                </span>
            </div>

            <div class="telemetry-grid">
                <article class="telemetry-card">
                    <span class="telemetry-label">
                        Motor A RPM
                    </span>

                    <div class="telemetry-value">
                        <span id="rpmA">0.00</span>
                        <span class="telemetry-unit">RPM</span>
                    </div>
                </article>

                <article class="telemetry-card">
                    <span class="telemetry-label">
                        Motor B RPM
                    </span>

                    <div class="telemetry-value">
                        <span id="rpmB">0.00</span>
                        <span class="telemetry-unit">RPM</span>
                    </div>
                </article>

                <article class="telemetry-card">
                    <span class="telemetry-label">
                        Motor A Speed
                    </span>

                    <div class="telemetry-value">
                        <span id="speedA">0.000</span>
                        <span class="telemetry-unit">m/s</span>
                    </div>
                </article>

                <article class="telemetry-card">
                    <span class="telemetry-label">
                        Motor B Speed
                    </span>

                    <div class="telemetry-value">
                        <span id="speedB">0.000</span>
                        <span class="telemetry-unit">m/s</span>
                    </div>
                </article>

                <article class="telemetry-card wide">
                    <span class="telemetry-label">
                        Average Wheel Speed
                    </span>

                    <div class="telemetry-value">
                        <span id="averageSpeed">0.000</span>
                        <span class="telemetry-unit">m/s</span>
                    </div>
                </article>

                <article class="telemetry-card wide">
                    <span class="telemetry-label">
                        Average Wheel Travel
                    </span>

                    <div class="telemetry-value">
                        <span id="travelDistance">0.000</span>
                        <span class="telemetry-unit">m</span>
                    </div>
                </article>

                <article class="telemetry-card">
                    <span class="telemetry-label">
                        Motor A Count
                    </span>

                    <div
                        class="telemetry-value"
                        id="countA"
                    >
                        0
                    </div>
                </article>

                <article class="telemetry-card">
                    <span class="telemetry-label">
                        Motor B Count
                    </span>

                    <div
                        class="telemetry-value"
                        id="countB"
                    >
                        0
                    </div>
                </article>

                <article class="telemetry-card">
                    <span class="telemetry-label">
                        Target Angle
                    </span>

                    <div class="telemetry-value">
                        <span id="targetAngle">0.00</span>
                        <span class="telemetry-unit">&deg;</span>
                    </div>
                </article>

                <article class="telemetry-card">
                    <span class="telemetry-label">
                        Current Angle
                    </span>

                    <div class="telemetry-value">
                        <span id="currentAngle">0.00</span>
                        <span class="telemetry-unit">&deg;</span>
                    </div>
                </article>

                <article class="telemetry-card wide">
                    <span class="telemetry-label">
                        Angle Error
                    </span>

                    <div class="telemetry-value">
                        <span id="angleError">0.00</span>
                        <span class="telemetry-unit">&deg;</span>
                    </div>
                </article>

                <article class="telemetry-card wide">
                    <span class="telemetry-label">
                        Current Robot Command
                    </span>

                    <div
                        class="telemetry-value"
                        id="currentCommand"
                    >
                        stop
                    </div>
                </article>
            </div>

            <button
                id="resetButton"
                class="button reset-button"
                type="button"
            >
                Reset Travel Distance
            </button>
        </section>
    </main>

    <script>
        (() => {
            "use strict";

            const COMMAND_REPEAT_MS = 160;
            const TELEMETRY_UPDATE_MS = 250;
            const REQUEST_TIMEOUT_MS = 1800;

            const elements = {
                status: document.getElementById("status"),
                connection: document.getElementById("connection"),
                connectionText:
                    document.getElementById("connectionText"),

                stopButton: document.getElementById("stopButton"),
                resetButton: document.getElementById("resetButton"),
                left90Button:
                    document.getElementById("left90Button"),
                right90Button:
                    document.getElementById("right90Button"),

                rpmA: document.getElementById("rpmA"),
                rpmB: document.getElementById("rpmB"),
                speedA: document.getElementById("speedA"),
                speedB: document.getElementById("speedB"),
                averageSpeed:
                    document.getElementById("averageSpeed"),
                travelDistance:
                    document.getElementById("travelDistance"),
                countA: document.getElementById("countA"),
                countB: document.getElementById("countB"),
                currentCommand:
                    document.getElementById("currentCommand"),
                targetAngle:
                    document.getElementById("targetAngle"),
                currentAngle:
                    document.getElementById("currentAngle"),
                angleError:
                    document.getElementById("angleError"),
                lastUpdate:
                    document.getElementById("lastUpdate")
            };

            const movementButtons = Array.from(
                document.querySelectorAll(".movement-button")
            );

            const keyboardCommands = {
                ArrowUp: "forward",
                w: "forward",
                W: "forward",

                ArrowDown: "backward",
                s: "backward",
                S: "backward",

                ArrowLeft: "left",
                a: "left",
                A: "left",

                ArrowRight: "right",
                d: "right",
                D: "right"
            };

            let activeCommand = null;
            let activeButton = null;
            let activePointerId = null;
            let commandTimer = null;

            let movementRequestRunning = false;
            let telemetryRequestRunning = false;
            let latestStatusRequest = 0;
            let connectionState = "checking";

            function setStatus(message, type = "normal") {
                elements.status.textContent = message;
                elements.status.classList.remove("busy", "error");

                if (type === "busy") {
                    elements.status.classList.add("busy");
                }

                if (type === "error") {
                    elements.status.classList.add("error");
                }
            }

            function setConnection(state) {
                if (connectionState === state) {
                    return;
                }

                connectionState = state;

                elements.connection.classList.remove(
                    "online",
                    "offline"
                );

                if (state === "online") {
                    elements.connection.classList.add("online");
                    elements.connectionText.textContent =
                        "Robot connected";
                    return;
                }

                if (state === "offline") {
                    elements.connection.classList.add("offline");
                    elements.connectionText.textContent =
                        "Robot disconnected";
                    return;
                }

                elements.connectionText.textContent =
                    "Checking connection";
            }

            function formatNumber(value, decimalPlaces) {
                const number = Number(value);

                if (!Number.isFinite(number)) {
                    return "--";
                }

                return number.toFixed(decimalPlaces);
            }

            function formatInteger(value) {
                const number = Number(value);

                if (!Number.isFinite(number)) {
                    return "--";
                }

                return Math.round(number).toString();
            }

            async function fetchWithTimeout(
                url,
                options = {},
                timeout = REQUEST_TIMEOUT_MS
            ) {
                const controller = new AbortController();

                const timeoutId = window.setTimeout(() => {
                    controller.abort();
                }, timeout);

                try {
                    return await fetch(url, {
                        ...options,
                        cache: "no-store",
                        signal: controller.signal
                    });
                } finally {
                    window.clearTimeout(timeoutId);
                }
            }

            async function sendMovementCommand(command) {
                if (movementRequestRunning) {
                    return;
                }

                movementRequestRunning = true;

                try {
                    const response = await fetchWithTimeout(
                        "/cmd?move=" +
                            encodeURIComponent(command)
                    );

                    if (!response.ok) {
                        throw new Error(
                            "HTTP error " + response.status
                        );
                    }

                    setConnection("online");
                } catch (error) {
                    console.error(
                        "Movement command failed:",
                        error
                    );

                    setConnection("offline");
                    setStatus("Connection error", "error");
                } finally {
                    movementRequestRunning = false;
                }
            }

            async function sendControlCommand(
                command,
                pendingMessage,
                successFallback
            ) {
                const requestId = ++latestStatusRequest;

                setStatus(pendingMessage, "busy");

                try {
                    const response = await fetchWithTimeout(
                        "/cmd?move=" +
                            encodeURIComponent(command)
                    );

                    if (!response.ok) {
                        throw new Error(
                            "HTTP error " + response.status
                        );
                    }

                    const responseText =
                        (await response.text()).trim();

                    setConnection("online");

                    if (requestId === latestStatusRequest) {
                        setStatus(
                            responseText || successFallback
                        );
                    }

                    return true;
                } catch (error) {
                    console.error(
                        "Control command failed:",
                        error
                    );

                    setConnection("offline");

                    if (requestId === latestStatusRequest) {
                        setStatus("Connection error", "error");
                    }

                    return false;
                }
            }

            function clearCommandTimer() {
                if (commandTimer !== null) {
                    window.clearInterval(commandTimer);
                    commandTimer = null;
                }
            }

            function clearActiveButton() {
                if (activeButton !== null) {
                    activeButton.classList.remove("active");
                    activeButton = null;
                }
            }

            function startMovement(command, button = null) {
                if (activeCommand === command) {
                    return;
                }

                clearCommandTimer();
                clearActiveButton();

                activeCommand = command;
                activeButton = button;

                if (activeButton !== null) {
                    activeButton.classList.add("active");
                }

                setStatus("Moving " + command, "busy");
                sendMovementCommand(command);

                commandTimer = window.setInterval(() => {
                    if (activeCommand === command) {
                        sendMovementCommand(command);
                    }
                }, COMMAND_REPEAT_MS);
            }

            function stopMovement(sendStop = true) {
                clearCommandTimer();
                clearActiveButton();

                activeCommand = null;
                activePointerId = null;

                if (sendStop) {
                    sendControlCommand(
                        "stop",
                        "Stopping robot",
                        "Robot stopped"
                    );
                }
            }

            function handlePointerDown(event, button) {
                if (
                    event.pointerType === "mouse" &&
                    event.button !== 0
                ) {
                    return;
                }

                event.preventDefault();

                activePointerId = event.pointerId;

                try {
                    button.setPointerCapture(event.pointerId);
                } catch (error) {
                    console.warn(
                        "Pointer capture unavailable:",
                        error
                    );
                }

                startMovement(
                    button.dataset.command,
                    button
                );
            }

            function handlePointerRelease(event) {
                if (
                    activePointerId !== null &&
                    event.pointerId !== activePointerId
                ) {
                    return;
                }

                event.preventDefault();
                stopMovement(true);
            }

            movementButtons.forEach((button) => {
                button.addEventListener(
                    "pointerdown",
                    (event) => {
                        handlePointerDown(event, button);
                    }
                );

                button.addEventListener(
                    "pointerup",
                    handlePointerRelease
                );

                button.addEventListener(
                    "pointercancel",
                    handlePointerRelease
                );

                button.addEventListener(
                    "lostpointercapture",
                    () => {
                        if (activeButton === button) {
                            stopMovement(true);
                        }
                    }
                );

                button.addEventListener(
                    "contextmenu",
                    (event) => {
                        event.preventDefault();
                    }
                );
            });

            elements.stopButton.addEventListener(
                "pointerdown",
                (event) => {
                    event.preventDefault();
                    stopMovement(true);
                }
            );

            elements.left90Button.addEventListener(
                "click",
                () => {
                    stopMovement(false);

                    sendControlCommand(
                        "left90",
                        "Starting left 90-degree turn",
                        "Left 90-degree turn requested"
                    );
                }
            );

            elements.right90Button.addEventListener(
                "click",
                () => {
                    stopMovement(false);

                    sendControlCommand(
                        "right90",
                        "Starting right 90-degree turn",
                        "Right 90-degree turn requested"
                    );
                }
            );

            async function resetDistance() {
                elements.resetButton.disabled = true;
                setStatus("Resetting travel distance", "busy");

                try {
                    const response = await fetchWithTimeout(
                        "/reset_distance"
                    );

                    if (!response.ok) {
                        throw new Error(
                            "HTTP error " + response.status
                        );
                    }

                    const responseText =
                        (await response.text()).trim();

                    elements.travelDistance.textContent =
                        "0.000";

                    setConnection("online");

                    setStatus(
                        responseText ||
                            "Travel distance reset"
                    );
                } catch (error) {
                    console.error(
                        "Distance reset failed:",
                        error
                    );

                    setConnection("offline");
                    setStatus(
                        "Distance reset failed",
                        "error"
                    );
                } finally {
                    elements.resetButton.disabled = false;
                }
            }

            elements.resetButton.addEventListener(
                "click",
                resetDistance
            );

            async function updateTelemetry() {
                if (telemetryRequestRunning) {
                    return;
                }

                telemetryRequestRunning = true;

                try {
                    const response = await fetchWithTimeout(
                        "/data"
                    );

                    if (!response.ok) {
                        throw new Error(
                            "HTTP error " + response.status
                        );
                    }

                    const data = await response.json();

                    elements.rpmA.textContent =
                        formatNumber(data.rpmA, 2);

                    elements.rpmB.textContent =
                        formatNumber(data.rpmB, 2);

                    elements.speedA.textContent =
                        formatNumber(data.speedA, 3);

                    elements.speedB.textContent =
                        formatNumber(data.speedB, 3);

                    elements.averageSpeed.textContent =
                        formatNumber(data.averageSpeed, 3);

                    elements.travelDistance.textContent =
                        formatNumber(data.travelDistance, 3);

                    elements.countA.textContent =
                        formatInteger(data.countA);

                    elements.countB.textContent =
                        formatInteger(data.countB);

                    elements.targetAngle.textContent =
                        formatNumber(data.target, 2);

                    elements.currentAngle.textContent =
                        formatNumber(data.current, 2);

                    elements.angleError.textContent =
                        formatNumber(data.error, 2);

                    elements.currentCommand.textContent =
                        typeof data.command === "string"
                            ? data.command
                            : "unknown";

                    elements.lastUpdate.textContent =
                        "Updated " +
                        new Date().toLocaleTimeString([], {
                            hour: "2-digit",
                            minute: "2-digit",
                            second: "2-digit"
                        });

                    setConnection("online");
                } catch (error) {
                    console.error(
                        "Telemetry update failed:",
                        error
                    );

                    setConnection("offline");
                    elements.lastUpdate.textContent =
                        "Telemetry unavailable";
                } finally {
                    telemetryRequestRunning = false;
                }
            }

            document.addEventListener(
                "keydown",
                (event) => {
                    const target = event.target;

                    if (
                        target instanceof HTMLInputElement ||
                        target instanceof HTMLTextAreaElement ||
                        target instanceof HTMLSelectElement
                    ) {
                        return;
                    }

                    if (event.code === "Space") {
                        event.preventDefault();

                        if (!event.repeat) {
                            stopMovement(true);
                        }

                        return;
                    }

                    const command =
                        keyboardCommands[event.key];

                    if (!command || event.repeat) {
                        return;
                    }

                    event.preventDefault();

                    const matchingButton =
                        movementButtons.find(
                            (button) =>
                                button.dataset.command ===
                                command
                        ) || null;

                    startMovement(command, matchingButton);
                }
            );

            document.addEventListener(
                "keyup",
                (event) => {
                    const command =
                        keyboardCommands[event.key];

                    if (
                        command &&
                        activeCommand === command
                    ) {
                        event.preventDefault();
                        stopMovement(true);
                    }
                }
            );

            window.addEventListener("blur", () => {
                if (activeCommand !== null) {
                    stopMovement(true);
                }
            });

            document.addEventListener(
                "visibilitychange",
                () => {
                    if (
                        document.hidden &&
                        activeCommand !== null
                    ) {
                        stopMovement(true);
                    }
                }
            );

            window.addEventListener("pagehide", () => {
                clearCommandTimer();

                fetch("/cmd?move=stop", {
                    method: "GET",
                    cache: "no-store",
                    keepalive: true
                }).catch(() => {});
            });

            setConnection("checking");
            updateTelemetry();

            window.setInterval(
                updateTelemetry,
                TELEMETRY_UPDATE_MS
            );
        })();
    </script>
</body>
</html>
)rawliteral";

#endif // CONTROL_PAGE_H