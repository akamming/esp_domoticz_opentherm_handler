function wifiSignalStrength(rssi) {
    if (typeof rssi !== 'number' || !Number.isFinite(rssi)) return null;
    if (rssi >= -60) return { label: 'Strong', bars: 4 };
    if (rssi >= -70) return { label: 'Good', bars: 3 };
    if (rssi >= -80) return { label: 'Fair', bars: 2 };
    return { label: 'Weak', bars: 1 };
}

function renderWifiSignal(indicator, signal) {
    indicator.className = 'wifi-signal' + (signal ? ' wifi-signal-' + signal.label.toLowerCase() : '');
    while (indicator.children.length < 4) indicator.appendChild(document.createElement('span'));
    for (let i = 0; i < indicator.children.length; i++) {
        indicator.children[i].classList.toggle('active', !!signal && i < signal.bars);
    }
}

let lastWifiData = null;
function updateWifiStatus(data) {
    lastWifiData = data;
    const status = document.getElementById('wifiStatus');
    const signal = data && data.WiFiConnected === true ? wifiSignalStrength(data.WiFiRSSI) : null;
    const text = signal ? t('WiFi {strength} ({rssi} dBm)', { strength: t(signal.label), rssi: data.WiFiRSSI }) :
                 t(data && data.WiFiConnected === false ? 'WiFi disconnected' : 'WiFi status unavailable');
    renderWifiSignal(status.querySelector('.wifi-signal'), signal);
    status.querySelector('.wifi-status-text').textContent = text;
    status.dataset.tip = text;
}
document.addEventListener('languagechange', function () {
    if (document.getElementById('wifiStatus')) updateWifiStatus(lastWifiData);
});
