let translations = {};
let currentLanguage = 'en';
let languageRequest = 0;
const originalText = new WeakMap();
const originalAttributes = new WeakMap();

function t(key, values = {}) {
    let text = Object.prototype.hasOwnProperty.call(translations, key) ? translations[key] : key;
    for (const [name, value] of Object.entries(values)) {
        text = text.split('{' + name + '}').join(String(value));
    }
    return text;
}

function applyTranslations() {
    const walker = document.createTreeWalker(document.body, NodeFilter.SHOW_TEXT);
    while (walker.nextNode()) {
        const node = walker.currentNode;
        if (node.parentElement.closest('script, style, textarea, .json-display')) continue;
        const original = originalText.get(node) || node.nodeValue;
        const key = original.trim();
        if (!Object.prototype.hasOwnProperty.call(translations, key) && !originalText.has(node)) continue;
        originalText.set(node, original);
        const start = original.indexOf(key);
        node.nodeValue = original.slice(0, start) + t(key) + original.slice(start + key.length);
    }
    document.querySelectorAll('[title], [aria-label], [placeholder]').forEach(element => {
        let originals = originalAttributes.get(element);
        if (!originals) {
            originals = {};
            originalAttributes.set(element, originals);
        }
        for (const name of ['title', 'aria-label', 'placeholder']) {
            if (!element.hasAttribute(name)) continue;
            const original = originals[name] || element.getAttribute(name);
            if (Object.prototype.hasOwnProperty.call(translations, original)) {
                originals[name] = original;
                element.setAttribute(name, t(original));
            }
        }
    });
    document.documentElement.lang = currentLanguage;
    document.title = t(document.titleKey || document.title);
    document.dispatchEvent(new Event('languagechange'));
}

function showLanguageError(message) {
    let notice = document.getElementById('languageError');
    if (!notice) {
        notice = document.createElement('p');
        notice.id = 'languageError';
        notice.setAttribute('role', 'alert');
        notice.style.cssText = 'padding:8px;color:#aa4040;background:#fff';
        document.body.prepend(notice);
    }
    notice.textContent = message;
}

async function setLanguage(language) {
    if (language !== 'en' && language !== 'nl') throw new Error('Unsupported language: ' + language);
    const request = ++languageRequest;
    const response = await fetch('/lang-' + language + '.json', { cache: 'no-store' });
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const dictionary = await response.json();
    if (!dictionary || Array.isArray(dictionary) || typeof dictionary !== 'object' ||
        Object.values(dictionary).some(value => typeof value !== 'string')) {
        throw new Error('Invalid language file');
    }
    if (request !== languageRequest) return;
    currentLanguage = language;
    translations = dictionary;
    const notice = document.getElementById('languageError');
    if (notice) notice.remove();
    applyTranslations();
}

document.addEventListener('DOMContentLoaded', async function () {
    document.titleKey = document.title;
    let configLoaded = false;
    try {
        const response = await fetch('/getconfig', { cache: 'no-store' });
        if (!response.ok) throw new Error('HTTP ' + response.status);
        const config = await response.json();
        const language = config.language === undefined ? 'en' : config.language;
        if (language !== 'en' && language !== 'nl') throw new Error('Unsupported language: ' + language);
        const select = document.getElementById('language');
        if (select) select.value = language;
        configLoaded = true;
        await setLanguage(language);
    } catch (error) {
        console.error('Could not load interface language:', error);
        showLanguageError('Could not load interface language: ' + error.message);
    } finally {
        const select = document.getElementById('language');
        if (select) select.disabled = !configLoaded;
    }
});
