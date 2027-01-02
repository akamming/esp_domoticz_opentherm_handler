// Holds periodic updates while the page is hidden or its window has no focus.
const waitingPolls = new Set();

function pageIsActive() {
    return !document.hidden && document.hasFocus();
}

function schedulePoll(task, delay) {
    return setTimeout(function () {
        if (pageIsActive()) task();
        else waitingPolls.add(task);
    }, delay);
}

function resumePolls() {
    if (!pageIsActive()) return;
    const tasks = Array.from(waitingPolls);
    waitingPolls.clear();
    tasks.forEach(function (task) { task(); });
}

window.addEventListener('focus', resumePolls);
document.addEventListener('visibilitychange', resumePolls);

function renderTemperatureSources(element, json) {
    const sourceName = {
        mqtt: t('MQTT'),
        local: t('Local sensor'),
        boiler: t('Boiler sensor'),
        none: t('Unavailable')
    };
    const roomSource = sourceName[json.RoomTemperatureSource] || t('Unavailable');
    const outsideSource = sourceName[json.OutsideTemperatureSource] || t('Unavailable');
    const roomState = t(json.RoomTemperatureValid === true ? 'Available' : 'Unavailable');
    const outsideState = t(json.OutsideTemperatureValid === true ? 'Available' : 'Unavailable');
    const lines = [
        t('Room temperature: {source} ({status})', { source: roomSource, status: roomState }),
        t('Outside temperature: {source} ({status})', { source: outsideSource, status: outsideState })
    ];
    if (json.RoomTemperatureSource === 'mqtt' && Number.isFinite(json.RoomTemperatureAgeSeconds)) {
        lines.push(t('Last room MQTT message: {minutes} min ago; measurement time unknown', {
            minutes: Math.floor(json.RoomTemperatureAgeSeconds / 60)
        }));
    }
    if (json.OutsideTemperatureSource === 'mqtt' && Number.isFinite(json.OutsideTemperatureAgeSeconds)) {
        lines.push(t('Last outside MQTT message: {minutes} min ago; measurement time unknown', {
            minutes: Math.floor(json.OutsideTemperatureAgeSeconds / 60)
        }));
    }
    if (json.RoomTemperatureSource === 'mqtt' || json.OutsideTemperatureSource === 'mqtt') {
        lines.push(t('MQTT warning after 15 min without a message; the controller timeout remains 60 min.'));
    }
    element.textContent = lines.join('\n');
}

function temperatureWarnings(json) {
    const warnings = [];
    if (json.RoomTemperatureValid === false) {
        warnings.push(t('Room temperature unavailable, invalid or too old. The controller may use an incorrect value; check the sensor.'));
    }
    if (json.OutsideTemperatureValid === false && json.weatherDependentMode &&
        json.climateMode !== 'off' && !json.HolidayMode) {
        warnings.push(t('Outside temperature unavailable or invalid. Weather control may use an incorrect value or stop; check the sensor.'));
    }
    if (typeof json.RoomTemperatureValid !== 'boolean' || typeof json.OutsideTemperatureValid !== 'boolean' ||
        typeof json.MQTTenabled !== 'boolean') {
        warnings.push(t('Temperature and connection status unavailable. Update the firmware and web interface together.'));
    }
    return warnings;
}

let backendConnected = true;
let connectionBanner;

function renderBackendConnection() {
    if (!connectionBanner) return;
    connectionBanner.hidden = backendConnected;
    connectionBanner.querySelector('strong').textContent = t('Connection to the device lost');
    connectionBanner.querySelector('span').textContent =
        t('Displayed information may be outdated. Reconnecting automatically.');
}

function setBackendConnected(connected) {
    if (backendConnected === connected) return;
    backendConnected = connected;
    renderBackendConnection();
}

document.addEventListener('DOMContentLoaded', function () {
    connectionBanner = document.createElement('div');
    connectionBanner.className = 'connection-banner';
    connectionBanner.setAttribute('role', 'alert');
    connectionBanner.hidden = true;
    connectionBanner.append(document.createElement('strong'), document.createElement('span'));
    document.body.appendChild(connectionBanner);
    renderBackendConnection();
});
document.addEventListener('languagechange', renderBackendConnection);
