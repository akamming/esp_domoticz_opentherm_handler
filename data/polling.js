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
