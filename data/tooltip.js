// Shows the text in data-tip (a translation key or an already translated text):
// on mouse hover, on keyboard focus, and on touch devices via an info icon or by tapping.
(function () {
    const DELAY = 400;
    const CONTROLS = 'button, a, select, input, canvas';

    const style = document.createElement('style');
    style.textContent =
        '.tooltip{position:fixed;z-index:100;box-sizing:border-box;max-width:min(270px,calc(100vw - 16px));' +
        'padding:7px 10px;border-radius:6px;background:#18243a;color:#fff;box-shadow:0 4px 12px rgba(0,0,0,.25);' +
        'font:400 13px/1.4 system-ui,-apple-system,"Segoe UI",sans-serif;letter-spacing:normal;text-transform:none;' +
        'white-space:pre-line;pointer-events:none}' +
        '.tooltip[hidden]{display:none}' +
        '.tip-wrap{display:inline-grid;position:relative;max-width:100%}' +
        '.tip-anchor{position:relative}' +
        '.tip-info{display:none}' +
        '@media (hover:none){' +
        '.tip-info{display:flex;position:absolute;top:-7px;right:-7px;z-index:2;align-items:center;justify-content:center;' +
        'width:20px;height:20px;min-height:0;margin:0;padding:0;border:0;border-radius:50%;background:transparent;' +
        'color:#526bc5;font:400 16px/1 system-ui,sans-serif;cursor:pointer}' +
        '.tip-info::before{content:"\\24D8"}' +
        '.field>.tip-info{top:-3px;right:0}' +
        '.check-row>.tip-info,.read-only-status>.tip-info{position:static;flex:0 0 auto}' +
        '}';
    document.head.appendChild(style);

    let tooltip = null;
    let shown = null;
    let hovered = null;
    let timer = null;
    let keyboard = false;
    let pointerType = 'mouse';
    let shownBeforePress = null;

    function translate(text) {
        return typeof t === 'function' ? t(text) : text;
    }

    function position() {
        const rect = shown.getBoundingClientRect();
        const width = tooltip.offsetWidth;
        const height = tooltip.offsetHeight;
        const left = Math.max(8, Math.min(rect.left + (rect.width - width) / 2,
            document.documentElement.clientWidth - width - 8));
        const top = rect.top - height - 8;
        tooltip.style.left = left + 'px';
        tooltip.style.top = (top >= 8 ? top : rect.bottom + 8) + 'px';
    }

    function show(element) {
        hide();
        if (!element.isConnected || !element.dataset.tip) return;
        if (!tooltip) {
            tooltip = document.createElement('div');
            tooltip.className = 'tooltip';
            tooltip.id = 'tooltip';
            tooltip.setAttribute('role', 'tooltip');
            document.body.appendChild(tooltip);
        }
        shown = element;
        tooltip.textContent = translate(element.dataset.tip);
        tooltip.hidden = false;
        const described = element.querySelector('input, select, output, .status-value') || element;
        described.setAttribute('aria-describedby', 'tooltip');
        position();
    }

    function hide() {
        clearTimeout(timer);
        if (!shown) return;
        tooltip.hidden = true;
        document.querySelectorAll('[aria-describedby="tooltip"]').forEach(function (element) {
            element.removeAttribute('aria-describedby');
        });
        shown = null;
    }

    function infoButton(owner) {
        const button = document.createElement('button');
        button.type = 'button';
        button.className = 'tip-info';
        button.setAttribute('aria-label', translate('More information'));
        button.tipOwner = owner;
        return button;
    }

    function decorate(element) {
        if (element.tipReady) return;
        element.tipReady = true;
        if (element.matches('button, a, select, input')) {
            const wrap = document.createElement('span');
            wrap.className = 'tip-wrap';
            element.before(wrap);
            wrap.append(element, infoButton(element));
        } else if (element.querySelector(CONTROLS + ', output, .status-value')) {
            element.classList.add('tip-anchor');
            // Appended last so that a <label> keeps referring to its own control
            element.appendChild(infoButton(element));
            if (element.querySelector('input:disabled, output, .status-value')) element.tabIndex = 0;
        } else {
            element.tabIndex = 0;
        }
    }

    function decorateAll() {
        document.querySelectorAll('[data-tip]').forEach(decorate);
        // Keep an open tooltip up to date when its text changes
        if (shown) {
            const text = translate(shown.dataset.tip);
            if (!shown.isConnected) hide();
            else if (tooltip.textContent !== text) tooltip.textContent = text;
        }
    }

    function tipTarget(node) {
        return node instanceof Element ? node.closest('[data-tip]') : null;
    }

    document.addEventListener('pointerover', function (event) {
        if (event.pointerType === 'touch') return;
        const element = tipTarget(event.target);
        if (element === hovered) return;
        hovered = element;
        hide();
        if (element) timer = setTimeout(show, DELAY, element);
    });
    document.addEventListener('pointerout', function (event) {
        if (event.pointerType === 'touch' || event.relatedTarget) return;
        hovered = null;
        hide();
    });
    document.addEventListener('pointerdown', function (event) {
        keyboard = false;
        pointerType = event.pointerType;
        shownBeforePress = shown;
        hide();
    }, true);
    document.addEventListener('click', function (event) {
        // Keyboard activation has no preceding pointerdown
        const previous = event.detail === 0 ? shown : shownBeforePress;
        const info = event.target.closest('.tip-info');
        if (info) {
            event.preventDefault();
            event.stopPropagation();
            if (previous === info.tipOwner) hide();
            else show(info.tipOwner);
            return;
        }
        const element = tipTarget(event.target);
        if (pointerType === 'touch' && element && !element.querySelector(CONTROLS) &&
            !element.matches(CONTROLS) && previous !== element) {
            show(element);
        }
    }, true);
    document.addEventListener('keydown', function (event) {
        keyboard = true;
        if (event.key === 'Escape') hide();
    }, true);
    document.addEventListener('focusin', function (event) {
        if (!keyboard || event.target.matches('.tip-info')) return;
        const element = tipTarget(event.target);
        if (element) show(element);
    });
    document.addEventListener('focusout', function (event) {
        if (keyboard || event.target.matches('.tip-info')) hide();
    });
    window.addEventListener('scroll', hide, true);
    window.addEventListener('resize', hide);
    document.addEventListener('languagechange', function () {
        document.querySelectorAll('.tip-info').forEach(function (button) {
            button.setAttribute('aria-label', translate('More information'));
        });
        hide();
    });

    document.addEventListener('DOMContentLoaded', function () {
        decorateAll();
        new MutationObserver(decorateAll).observe(document.body,
            { childList: true, subtree: true, attributes: true, attributeFilter: ['data-tip'] });
    });
})();
