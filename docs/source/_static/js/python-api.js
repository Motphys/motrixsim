// Enhance PyData's existing links rather than building a second symbol index.
document.addEventListener('DOMContentLoaded', () => {
    const nav = document.getElementById('pst-page-toc-nav');
    if (!nav || !document.querySelector('article dl.py dt.sig')) return;

    const zh = document.documentElement.lang.startsWith('zh');
    const feedback = document.createElement('span');
    feedback.className = 'api-feedback';
    feedback.setAttribute('role', 'status');
    document.body.append(feedback);
    let timer;
    function notify(text) {
        feedback.textContent = text;
        clearTimeout(timer);
        timer = setTimeout(() => { feedback.textContent = ''; }, 2000);
    }

    async function copy(text) {
        if (navigator.clipboard?.writeText) {
            try {
                await navigator.clipboard.writeText(text);
                return true;
            } catch {
                // Fall through for browsers that restrict clipboard permissions.
            }
        }
        // Plain HTTP previews on a LAN do not expose the Clipboard API.
        const field = document.createElement('textarea');
        field.value = text;
        field.className = 'api-copy-source';
        const focused = document.activeElement;
        document.body.append(field);
        field.select();
        try {
            return document.execCommand('copy');
        } catch {
            return false;
        } finally {
            field.remove();
            focused?.focus({ preventScroll: true });
        }
    }

    const actions = document.createElement('span');
    actions.className = 'api-actions';
    for (const [action, label] of [['name', zh ? '复制名称' : 'Copy name'], ['link', zh ? '复制链接' : 'Copy link']]) {
        const button = document.createElement('button');
        button.type = 'button';
        button.dataset.copy = action;
        button.textContent = label;
        actions.append(button);
    }
    const article = document.querySelector('article');
    for (const signature of article.querySelectorAll('dl.py > dt.sig[id]')) {
        signature.append(actions.cloneNode(true));
    }
    article.addEventListener('click', async event => {
        const button = event.target.closest('.api-actions button');
        if (!button) return;
        const id = button.closest('dt.sig').id;
        const url = new URL(location.href);
        url.search = '';
        url.hash = id;
        const name = button.dataset.copy === 'name';
        const ok = await copy(name ? id : url.href);
        if (!ok) notify(zh ? '复制失败，请检查剪贴板权限' : 'Copy failed. Check clipboard permissions.');
        else if (name) notify(zh ? '已复制完整名称' : 'Full name copied');
        else notify(zh ? '已复制链接' : 'Link copied');
    });

    const entries = [...nav.querySelectorAll('li.toc-entry')].map(item => {
        const link = item.querySelector(':scope > a');
        const group = item.querySelector(':scope > ul');
        const name = link.textContent.trim();
        const target = document.getElementById(decodeURIComponent(link.hash.slice(1)));
        return { item, link, group, name, target, key: `${name} ${target?.id || ''}`.toLowerCase(),
            isClass: target?.matches('dl.py.class > dt, dl.py.exception > dt') };
    });
    if (!entries.length) return;

    const tools = document.createElement('div');
    tools.className = 'api-filter';
    const input = document.createElement('input');
    input.type = 'search';
    input.placeholder = zh ? '筛选本页 API' : 'Filter this API page';
    input.setAttribute('aria-label', input.placeholder);
    input.setAttribute('aria-controls', nav.id);
    const status = document.createElement('span');
    status.setAttribute('role', 'status');
    const classLink = document.createElement('a');
    classLink.className = 'api-owner';
    classLink.hidden = true;
    tools.append(input, classLink, status);
    nav.before(tools);

    const groups = new Map();
    function expand(entry, open) {
        entry.group.hidden = !open;
        entry.toggle.setAttribute('aria-expanded', String(open));
    }

    entries.forEach((entry, index) => {
        const { item, link, group, name, isClass } = entry;
        const owner = groups.get(item.parentElement.parentElement);
        if (owner && name.startsWith(`${owner.name}.`)) {
            // Keep the fully qualified link and accessible name, shorten only the visible text.
            const label = link.querySelector('code .pre');
            if (label?.textContent === name) {
                link.setAttribute('aria-label', name);
                label.textContent = name.slice(owner.name.length + 1);
            }
        }
        if (!group || !isClass) return;
        groups.set(item, entry);
        item.classList.add('api-group');
        const toggle = document.createElement('button');
        toggle.type = 'button';
        toggle.className = 'api-toggle';
        toggle.setAttribute('aria-label', zh ? `${name} 的成员` : `Members of ${name}`);
        group.id ||= `api-members-${index}`;
        toggle.setAttribute('aria-controls', group.id);
        entry.toggle = toggle;
        link.before(toggle);
        toggle.addEventListener('click', () => expand(entry, group.hidden));
        expand(entry, false);
    });

    let current;
    function reveal(link) {
        if (!link || input.value.trim()) return;
        current?.removeAttribute('aria-current');
        current = link;
        link.setAttribute('aria-current', 'location');
        const owner = groups.get(link.closest('.api-group'));
        classLink.hidden = !owner;
        if (owner) {
            classLink.textContent = owner.name;
            classLink.href = owner.link.href;
        }
        for (let node = link.parentElement; node && node !== nav; node = node.parentElement) {
            if (groups.has(node)) expand(groups.get(node), true);
        }
        // Do not scroll the article when following the active heading in the sidebar.
        const panel = nav.closest('.bd-sidebar-secondary');
        if (!panel?.clientHeight) return;
        const rect = link.getBoundingClientRect();
        const bounds = panel.getBoundingClientRect();
        if (rect.top < bounds.top + tools.offsetHeight || rect.bottom > bounds.bottom) {
            panel.scrollTop += rect.top - bounds.top - panel.clientHeight * .4;
        }
    }

    let previous;
    function filter() {
        const query = input.value.trim().toLowerCase();
        if (query && !previous) previous = new Map([...groups.values()].map(e => [e, !e.group.hidden]));
        let count = 0;
        for (const entry of entries) {
            const match = entry.key.includes(query);
            entry.item.hidden = !match;
            if (match) count++;
        }
        // Work from leaves up so a matching member keeps every ancestor visible.
        for (const entry of [...entries].reverse()) {
            if (!entry.group) continue;
            const visible = !!entry.group.querySelector(':scope > li:not([hidden])');
            if (visible) entry.item.hidden = false;
            if (entry.toggle) {
                entry.toggle.hidden = !visible;
                expand(entry, query ? visible : (previous?.get(entry) ?? !entry.group.hidden));
            }
        }
        classLink.hidden = true;
        status.textContent = query ? (zh ? `${count} 个匹配项` : `${count} matches`) : '';
        if (!query) previous = null;
        nav.closest('.bd-sidebar-secondary').scrollTop = 0;
        if (!query) followArticle(true);
    }
    input.addEventListener('input', filter);
    input.addEventListener('keydown', event => {
        if (event.isComposing) return;
        if (event.key === 'Escape' && input.value) {
            event.preventDefault();
            event.stopPropagation();
            input.value = '';
            filter();
        }
        if (event.key === 'Enter' && input.value.trim()) {
            event.preventDefault();
            entries.find(e => e.key.includes(input.value.trim().toLowerCase()))?.link.click();
        }
    });

    // Hidden groups are not reliable scroll-spy targets. Search the visible article
    // in document order, using only logarithmically many layout reads per frame.
    const symbols = entries.filter(e => e.target?.matches('dt.sig'));
    const header = document.querySelector('.bd-header');
    function followArticle(force = false) {
        if (input.value.trim() || !symbols.length) return;
        const top = (header?.getBoundingClientRect().bottom || 0) + 24;
        let low = 0;
        let high = symbols.length;
        while (low < high) {
            const mid = (low + high) >>> 1;
            if (symbols[mid].target.getBoundingClientRect().top <= top) low = mid + 1;
            else high = mid;
        }
        const link = symbols[low - 1]?.link;
        if (!link) {
            current?.removeAttribute('aria-current');
            current = null;
            classLink.hidden = true;
        } else if (force || link !== current) {
            reveal(link);
        }
    }

    let pending = false;
    function scheduleUpdate() {
        if (pending) return;
        pending = true;
        requestAnimationFrame(() => {
            pending = false;
            followArticle();
        });
    }
    window.addEventListener('scroll', scheduleUpdate, { passive: true });
    window.addEventListener('resize', scheduleUpdate);
    document.getElementById('pst-secondary-sidebar-modal')?.addEventListener('toggle', () => followArticle(true));
    window.addEventListener('load', () => followArticle(true));
    followArticle();
});
