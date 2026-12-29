// OpenTherm data-ID 5, high byte: application-specific fault flags (bits 6 and 7 are reserved)
const FAULT_FLAGS = [
    'Service required',
    'Remote reset of the lockout is possible',
    'Water pressure too low',
    'Gas or flame fault',
    'Air pressure fault',
    'Water temperature too high'
];

// Display codes from the Intergas installation manual (Kombi Kompakt HRE, section 8.2).
// Assumes the OpenTherm manufacturer code equals the code on the boiler display.
function intergasFaultDescription(code) {
    if (code >= 10 && code <= 14) return t('Sensor fault S1');
    if (code >= 20 && code <= 24) return t('Sensor fault S2');
    switch (code) {
        case 1: return t('Temperature too high: bleed the system and check the pump and water pressure');
        case 2: return t('Sensors S1 and S2 are interchanged');
        case 4: return t('No flame signal: check the gas tap and press reset');
        case 5: return t('Poor flame signal');
        case 6:
        case 29:
        case 30: return t('Flame detection fault');
        case 8: return t('Incorrect fan speed');
        case 27: return t('Short circuit in the outside temperature sensor');
        default: return null;
    }
}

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
        const intergas = intergasFaultDescription(json.OemFaultCode);
        descriptions.push(intergas
            ? t('Manufacturer code {code} (on Intergas: {description})', { code: json.OemFaultCode, description: intergas })
            : t('Manufacturer code {code} (see the boiler manual)', { code: json.OemFaultCode }));
    }
    return { code: json.FaultCode, descriptions: descriptions };
}
