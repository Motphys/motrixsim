// Enhance the existing list-tables in place. Without JS they remain ordinary tables.
document.addEventListener('DOMContentLoaded', () => {
    const root = document.querySelector('article > section');
    if (!root) return;
    const zh = document.documentElement.lang.startsWith('zh');
    const t = (cn, en) => zh ? cn : en;
    const make = (tag, className, text = '') => {
        const el = document.createElement(tag);
        el.className = className;
        el.textContent = text;
        return el;
    };
    const tables = [...root.querySelectorAll('table.longtable')];
    const rows = tables.flatMap(table => [...table.tBodies[0].rows]);
    if (!rows.length || rows.some(r => r.cells.length !== 4 || !r.cells[1].querySelector('a[data-example]'))) return;

    const setup = make('details', 'examples-setup');
    setup.append(make('summary', '', t('运行准备、后端标签与 macOS 说明', 'Setup, backend labels and macOS')));
    const intro = root.querySelector(':scope > h1 + p');
    intro?.append(t('点击 CPU 或 GPU 标签可查看对应源码。', ' Select a CPU or GPU badge to view its source.'));
    const first = root.querySelector(':scope > section');
    for (const el of [...root.children]) {
        if (el === first) break;
        if (el.tagName !== 'H1' && el !== intro) setup.append(el);
    }
    const toolbar = make('div', 'examples-toolbar');
    const search = make('input', 'examples-search');
    search.type = 'search';
    search.placeholder = t('搜索文件名、功能或参数', 'Search files, descriptions or flags');
    search.setAttribute('aria-label', search.placeholder);
    const category = make('select', 'examples-category');
    category.setAttribute('aria-label', t('示例分类', 'Category'));
    category.add(new Option(t('全部分类', 'All categories'), ''));
    const backend = make('select', 'examples-backend');
    backend.setAttribute('aria-label', t('物理仿真后端', 'Physics backend'));
    backend.add(new Option(t('全部后端', 'All backends'), ''));
    backend.add(new Option('CPU', 'cpu'));
    backend.add(new Option('GPU', 'gpu'));
    backend.add(new Option('CPU + GPU', 'both'));
    const count = make('span', 'examples-count');
    count.setAttribute('role', 'status');
    const grid = make('button', '', t('网格', 'Grid'));
    const list = make('button', '', t('列表', 'List'));
    const views = make('div', 'examples-views');
    views.append(grid, list);
    toolbar.append(search, category, backend, views, count);
    const reset = make('button', 'examples-reset', t('无匹配示例，清除筛选', 'No matches. Clear filters'));
    first.before(setup, toolbar, reset);
    root.classList.add('examples-gallery');

    const source = make('dialog', 'examples-source');
    const pathLabel = make('strong', '');
    const download = make('a', '', t('下载', 'Download'));
    download.download = '';
    const dismiss = make('button', '', t('关闭', 'Close'));
    const copyCode = make('button', '', t('复制源码', 'Copy code'));
    const bar = make('div', 'examples-bar');
    bar.append(pathLabel, copyCode, download, dismiss);
    const content = make('div', 'examples-content');
    const feedback = make('span', 'examples-feedback');
    feedback.setAttribute('role', 'status');
    source.append(bar, content, feedback);
    source.setAttribute('aria-label', t('示例预览', 'Example preview'));
    root.append(source);
    dismiss.onclick = () => source.close();
    source.addEventListener('keydown', event => {
        if (event.key === 'Escape') {
            event.stopPropagation();
            source.close();
        }
    });
    source.addEventListener('close', () => {
        content.querySelector('video')?.pause();
        content.replaceChildren();
        feedback.textContent = '';
    });
    function openPreview(title, url, element, isCode = false) {
        pathLabel.textContent = title;
        download.href = url;
        copyCode.hidden = !isCode;
        copyCode.disabled = true;
        content.classList.toggle('highlight', isCode);
        content.replaceChildren(element);
        source.showModal();
    }
    async function showSource(event) {
        if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
        event.preventDefault();
        const file = event.currentTarget;
        const code = make('pre', '', t('加载中…', 'Loading…'));
        code.tabIndex = 0;
        openPreview(file.dataset.example, file.href, code, true);
        try {
            const response = file.dataset.tokens && await fetch(file.dataset.tokens);
            if (!response?.ok) throw new Error();
            const tokens = await response.json();
            const fragment = document.createDocumentFragment();
            for (const [cls, text] of tokens) fragment.append(cls ? make('span', cls, text) : text);
            code.replaceChildren(fragment);
        } catch {
            try {
                const response = await fetch(file.href);
                if (!response.ok) throw new Error();
                code.textContent = await response.text();
            } catch {
                code.textContent = t('预览不可用，请下载源码。', 'Preview unavailable. Download the source instead.');
                return;
            }
        }
        if (code.isConnected) copyCode.disabled = false;
    }

    function addPreview(image, title, videoLink) {
        image.loading = 'lazy';
        const zoom = make('button', 'examples-zoom');
        zoom.type = 'button';
        const label = videoLink ? t('播放演示', 'Play demo') : t('放大预览', 'Enlarge');
        zoom.setAttribute('aria-label', `${label}: ${title}`);
        image.replaceWith(zoom);
        zoom.append(image, make('span', videoLink ? 'has-video' : '', videoLink ? `▶ ${label}` : '⤢'));
        zoom.onclick = () => {
            if (videoLink) {
                const video = make('video', '');
                video.controls = video.playsInline = true;
                video.src = videoLink.href;
                openPreview(title, video.src, video);
                video.play().catch(() => { feedback.textContent = t('请点击播放或下载视频', 'Press play or download the video'); });
            } else {
                const full = image.cloneNode();
                full.loading = 'eager';
                openPreview(title, image.src, full);
            }
        };
        if (videoLink) videoLink.onclick = event => { event.preventDefault(); zoom.click(); };
    }

    const groups = tables.map(table => {
        const section = table.closest('section');
        const title = section.querySelector('h2, h3').textContent.replace(/#$/, '').trim();
        category.add(new Option(title, section.id));
        const parent = section.parentElement.closest('section');
        const items = [...table.tBodies[0].rows].map(row => {
            const [preview, files, args, description] = row.cells;
            const paths = [...files.querySelectorAll('a[data-example]')];
            const key = [title, row.textContent, ...paths.map(a => a.dataset.example)].join(' ').toLowerCase();
            const image = preview.querySelector('img');
            const name = files.querySelector('strong')?.textContent || paths[0].textContent;
            if (image) addPreview(image, name, description.querySelector('a[href$=".mp4"]'));
            if (args.textContent.trim() === '—') args.hidden = true;
            else {
                const options = make('details', 'examples-options');
                options.append(make('summary', '', t('运行参数', 'Arguments')), ...args.childNodes);
                args.append(options);
            }
            const controls = make('div', 'examples-controls');
            const cpu = !!files.querySelector('.ex-cpu');
            const gpu = !!files.querySelector('.ex-gpu');
            // Keep the plain Markdown download links as the no-JS fallback.
            const tags = make('span', 'examples-tags');
            for (const badge of files.querySelectorAll('.ex-cpu, .ex-gpu, .ex-pro')) {
                if (badge.classList.contains('ex-pro')) {
                    tags.append(badge);
                    continue;
                }
                const gpuTag = badge.classList.contains('ex-gpu');
                const file = gpuTag && paths[1] ? paths[1] : paths[0];
                const link = file.cloneNode(false);
                link.className = badge.className;
                link.textContent = badge.textContent;
                link.removeAttribute('download');
                link.title = `${t('查看源码', 'View source')}: ${file.dataset.example}`;
                link.setAttribute('aria-label', `${link.textContent} · ${link.title}`);
                link.addEventListener('click', showSource);
                tags.append(link);
                badge.remove();
            }
            if (cpu || gpu) {
                const heading = make('div', 'examples-heading');
                heading.append(make('strong', '', name), tags);
                files.replaceChildren(heading);
            }
            function addCommand(kind, command) {
                const label = t(`复制 ${kind} 命令`, `Copy ${kind} command`);
                const button = make('button', '', label);
                button.dataset.command = command;
                button.title = command;
                button.setAttribute('aria-label', `${label}: ${name}`);
                controls.append(button);
            }
            const path = paths[0].dataset.example;
            if (cpu) {
                const module = [...args.querySelectorAll('code')].find(el => el.textContent.startsWith('uv run python -m '));
                const extra = path.endsWith('/hello_usd.py') ? '--extra usd ' : '';
                addCommand('CPU', module?.textContent || `uv run ${extra}python ${path}`);
            }
            if (gpu) {
                const gpuPath = paths[1]?.dataset.example || path;
                const flag = cpu && paths.length === 1 ? ' --gpu' : '';
                addCommand('GPU', `uv run python ${gpuPath}${flag}`);
            }
            description.append(controls);
            return { row, key, cpu, gpu };
        });
        return { section, table, items, parent };
    });

    function setView(view) {
        root.dataset.view = view;
        grid.setAttribute('aria-pressed', String(view === 'grid'));
        list.setAttribute('aria-pressed', String(view === 'list'));
    }
    grid.onclick = () => setView('grid');
    list.onclick = () => setView('list');
    setView('grid');

    function filter() {
        const terms = search.value.trim().toLowerCase().split(/\s+/);
        let total = 0;
        for (const { section, table, items, parent } of groups) {
            const selected = !category.value || category.value === section.id || category.value === parent?.id;
            let matches = 0;
            for (const { row, key, cpu, gpu } of items) {
                const supported = { cpu, gpu, both: cpu && gpu };
                row.hidden = !selected || (backend.value && !supported[backend.value]) || !terms.every(term => key.includes(term));
                if (!row.hidden) matches++;
            }
            table.parentElement.hidden = !matches;
            section.hidden = !matches;
            if (matches && parent !== root) parent.hidden = false;
            total += matches;
        }
        count.textContent = t(`${total} 个示例`, `${total} examples`);
        reset.hidden = total !== 0;
    }
    function applyFilters() {
        filter();
        if (setup.getBoundingClientRect().bottom < 0) {
            setup.scrollIntoView({ block: 'start' });
        }
    }
    search.oninput = category.onchange = backend.onchange = applyFilters;
    function clear() {
        search.value = category.value = backend.value = '';
        filter();
    }
    reset.onclick = () => { clear(); search.focus(); };
    document.querySelector('#pst-page-toc-nav')?.addEventListener('click', event => {
        if (event.target.closest('a') && (category.value || search.value || backend.value)) clear();
    });
    window.addEventListener('hashchange', () => {
        if (document.querySelector(':target')?.closest('[hidden]')) {
            clear();
            document.querySelector(':target')?.scrollIntoView();
        }
    });
    filter();

    // HTTP on LAN may have no Clipboard API. Leave the exact command selectable on failure.
    const output = make('div', 'examples-output');
    output.setAttribute('role', 'status');
    toolbar.after(output);
    async function copy(text, container) {
        if (navigator.clipboard?.writeText) {
            try { await navigator.clipboard.writeText(text); return true; } catch { /* Try local selection. */ }
        }
        const field = make('textarea', 'examples-clipboard');
        field.value = text;
        container.append(field);
        const focused = document.activeElement;
        field.focus({ preventScroll: true });
        field.select();
        try { return document.execCommand('copy'); } catch { return false; }
        finally { field.remove(); focused?.focus({ preventScroll: true }); }
    }
    copyCode.onclick = async () => {
        const code = content.querySelector('pre');
        const ok = await copy(code.textContent, source);
        if (!code.isConnected) return;
        if (!ok) window.getSelection().selectAllChildren(code);
        feedback.textContent = ok ? t('源码已复制', 'Code copied') : t('已选中源码，请手动复制', 'Code selected. Copy manually.');
    };
    let timer;
    root.addEventListener('click', async event => {
        const button = event.target.closest('button[data-command]');
        if (!button) return;
        const command = button.dataset.command;
        clearTimeout(timer);
        const copied = await copy(command, root);
        if (copied) {
            output.textContent = t('已复制：', 'Copied: ') + command;
            timer = setTimeout(() => output.replaceChildren(), 3000);
        } else {
            const field = make('input', '');
            field.readOnly = true;
            field.value = command;
            field.setAttribute('aria-label', t('运行命令', 'Run command'));
            output.replaceChildren(t('手动复制', 'Copy manually'), field);
            field.select();
            const close = make('button', '', t('关闭', 'Close'));
            close.onclick = () => { output.replaceChildren(); button.focus(); };
            output.append(close);
        }
    });
});
