// OpenTherm data-ID 5, high byte: application-specific fault flags (bits 6 and 7 are reserved)
const FAULT_FLAGS = [
    'Service required',
    'Remote reset of the lockout is possible',
    'Water pressure too low',
    'Gas or flame fault',
    'Air pressure fault',
    'Water temperature too high'
];

function faultFlagDescriptions(code) {
    const descriptions = [];
    for (let bit = 0; bit < 8; bit++) {
        if (code & (1 << bit)) {
            descriptions.push(bit < FAULT_FLAGS.length ? t(FAULT_FLAGS[bit]) : t('Unknown fault flag (bit {bit})', { bit: bit }));
        }
    }
    return descriptions;
}

// Returns null when the boiler has not provided a fault code
function readFault(json) {
    if (!json || json.OpenThermStatus !== 'OK' || json.FaultCodeValid !== true) return null;
    const descriptions = faultFlagDescriptions(json.FaultCode);
    if (json.OemFaultCode) {
        descriptions.push(t('Manufacturer code {code} (see the boiler manual)', { code: json.OemFaultCode }));
    }
    return { code: json.FaultCode, descriptions: descriptions };
}
