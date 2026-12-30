#!/usr/bin/env python3
"""Generate third_party/index recipes from $WF_REFBUILD CMake builds.

Usage: third_party/refbuild/gen_mcpp.py [pkg...]
"""
import collections, glob, json, os, re, shlex, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
RB = os.environ.get('WF_REFBUILD', os.path.expanduser('~/.cache/worldforge/refbuild'))
TOOLCHAIN = os.path.expanduser('~/.mcpp')
NS = 'wf3p'

PKGS = {
    'boost':   {'version': '1.92.0', 'deps': {}},
    'flann':   {'version': '1.9.2',  'deps': {'compat.lz4': '1.10.0'}, 'only_targets': ['flann_cpp_s']},
    # extra_include_dirs: public dirs CMake only exposes via install (no own TU uses them)
    'opencv':  {'version': '5.0.0',  'deps': {'compat.zlib': '1.3.2', 'compat.eigen': '5.0.1'},
                'extra_include_dirs': ['*/include'],
                'license_files': ['*/3rdparty/libjpeg-turbo/LICENSE.md', '*/3rdparty/libpng/LICENSE']},
    'pcl':     {'version': '1.15.1', 'deps': {f'{NS}.boost': '1.92.0', f'{NS}.flann': '1.9.2', 'compat.eigen': '5.0.1'}},
    # Prefix bundled LZ4 symbols to avoid collisions with compat.lz4.
    'rtabmap': {'version': '0.24.2', 'deps': {f'{NS}.opencv': '5.0.0', f'{NS}.pcl': '1.15.1', 'compat.zlib': '1.3.2'},
                'private_symbols': ['corelib/src/rtflann/ext/lz4.c', 'corelib/src/rtflann/ext/lz4hc.c']},
    'onetbb':  {'version': '2023.3.0', 'deps': {}, 'only_targets': ['tbb']},
    # The libraries that open a stage and read its meshes and materials.
    # copied_headers: CMake copies the source tree's headers here, each behind a #line.
    # deploy: files the library reads at run time, looked for in usd/ beside the program. Their paths hold no glob:
    # below a glob's directory the whole path would be kept.
    'openusd': {'version': '26.11.1', 'deps': {f'{NS}.onetbb': '2023.3.0'}, 'copied_headers': 'include',
                'c_standard': 'gnu11',  # nanocolor.c calls strdup
                'only_targets': ['arch', 'tf', 'gf', 'js', 'trace', 'work', 'plug', 'vt', 'ts', 'pegtl', 'ar', 'kind',
                                 'sdf', 'pcp', 'sdr', 'usd', 'usdGeom', 'usdShade'],
                'deploy': [('build', 'usd_plugInfo.json', 'usd', 'plugInfo.json')] +
                          [('build', f'pxr/usd/{x}/plugInfo.json', f'usd/{x}/resources', None)
                           for x in ('ar', 'sdf', 'sdr', 'usd', 'usdGeom', 'usdShade')] +
                          [('src', f'OpenUSD-26.11.1/pxr/usd/{x}/generatedSchema.usda', f'usd/{x}/resources', None)
                           for x in ('usd', 'usdGeom', 'usdShade')]},
}
CXX_EXT = ('.cpp', '.cc', '.cxx')
DROP_EXACT = {'-c', '-MD', '-MMD', '-w', '--no-default-config', '-nostdlibinc', '-nostdinc++'}
DROP_PREFIX = ('-O', '-g', '-std=', '-W', '-fPIC', '-fPIE', '-fdiagnostics', '-fcolor', '-ffile-prefix-map')
DROP_DEFINES = {'NDEBUG'}  # the mcpp profile decides
# Boost's CMake interface defines steer MSVC auto-linking / dllimport; inert on ELF.
DROP_DEFINE_RE = re.compile(r'BOOST_\w+_(NO_LIB|STATIC_LINK|USE_LIB)(=.*)?$')


def upstream(pkg):
    urls = dict(re.findall(r'\[(\w+)\]=(\S+)', open(os.path.join(HERE, 'build.sh')).read()))
    sums = {l.split()[1]: l.split()[0] for l in open(os.path.join(RB, 'src/SHA256SUMS'))}
    return urls[pkg], sums[pkg]


def lua_str(s):
    if '\n' not in s and '"' not in s and '\\' not in s:
        return f'"{s}"'
    lvl = 0
    while f']{"=" * lvl}]' in s:
        lvl += 1
    eq = '=' * lvl
    return f'[{eq}[\n{s}]{eq}]' if s.startswith('\n') else f'[{eq}[{s}]{eq}]'


class Pkg:
    def __init__(self, name):
        self.name, self.cfg = name, PKGS[name]
        self.src = os.path.join(RB, 'src', name)
        self.bld = os.path.join(RB, 'build', name)
        self.prefix = os.path.join(RB, 'prefix')
        self.gen = {}          # 'mcpp_generated/<rel>' -> content
        self.include_dirs = []

    def map_path(self, p):
        """abs path -> descriptor path ('*/rel' | 'mcpp_generated/rel') or None (toolchain/dependency)."""
        p = os.path.normpath(p)
        if p.startswith(TOOLCHAIN) or p.startswith(self.prefix):
            return None
        for root, tag in ((self.src, '*'), (self.bld, 'mcpp_generated')):
            if p == root:
                return tag
            if p.startswith(root + '/'):
                return f'{tag}/{os.path.relpath(p, root)}'
        raise SystemExit(f'{self.name}: path outside src/build/prefix/toolchain: {p}')

    def rewrite(self, text):
        # Quoted source/build paths resolve through the descriptor's include dirs.
        text = text.replace('"' + self.src + '/', '"').replace('"' + self.bld + '/', '"')
        for root, tag in ((self.src, '<src>'), (self.bld, '<build>'), (RB, '<refbuild>'),
                          (os.path.expanduser('~'), '~')):
            text = text.replace(root, tag)
        return text

    def add_generated(self, abs_path):
        key = self.map_path(abs_path)
        copied = self.cfg.get('copied_headers')
        if copied and abs_path.startswith(f'{self.bld}/{copied}/'):
            original = os.path.join(self.src, os.path.relpath(abs_path, f'{self.bld}/{copied}'))
            if os.path.isfile(original):
                if open(abs_path).read().split('\n', 1)[1] != open(original).read():
                    raise SystemExit(f'{self.name}: {abs_path} is not a copy of {original}')
                return None
        if key and key.startswith('mcpp_generated/') and key not in self.gen:
            self.gen[key] = self.rewrite(open(abs_path, encoding='utf-8', errors='strict').read())
        return key

    def parse(self, e):
        a = e['arguments'] if 'arguments' in e else shlex.split(e['command'])
        a, defs, flags, i = a[1:], [], [], 0
        src_abs = os.path.normpath(os.path.join(e['directory'], e['file']))
        while i < len(a):
            x = a[i]
            if x in ('-o', '-MT', '-MF', '-MQ'):
                i += 1
            elif x in DROP_EXACT or x.startswith(DROP_PREFIX):
                pass
            elif x.startswith('-D'):
                d = x[2:] or a[(i := i + 1)]
                if d not in DROP_DEFINES and not DROP_DEFINE_RE.match(d) and d not in defs:
                    defs.append(d)
            elif x in ('-I', '-isystem', '-iquote') or re.match(r'-(I|isystem|iquote).', x):
                d = a[(i := i + 1)] if x in ('-I', '-isystem', '-iquote') else re.sub(r'^-(I|isystem|iquote)', '', x)
                m = self.map_path(os.path.join(e['directory'], d))
                if m and m not in self.include_dirs:
                    self.include_dirs.append(m)
            elif x == '-include':
                f = os.path.normpath(os.path.join(e['directory'], a[(i := i + 1)]))
                flags += ['-include', self.add_generated(f) if f.startswith(self.bld) else os.path.basename(f)]
            elif os.path.normpath(os.path.join(e['directory'], x)) == src_abs:
                pass
            else:
                flags.append(x)
            i += 1
        lang = 'cxx' if src_abs.endswith(CXX_EXT) else 'asm' if src_abs.endswith(('.S', '.s')) else 'c'
        return src_abs, lang, defs, flags

    def generate(self):
        db = json.load(open(os.path.join(self.bld, 'compile_commands.json')))
        # Exclude CMake build-time executables from the library.
        exe = set(re.findall(r'_EXECUTABLE_LINKER__(\S+?)_(?:Release|Debug|RelWithDebInfo|MinSizeRel)\b',
                             open(os.path.join(self.bld, 'build.ninja')).read()))
        db = [e for e in db if self.cmake_target(e) not in exe]
        only = self.cfg.get('only_targets')
        if only:
            db = [e for e in db if self.cmake_target(e) in only]
        tus = [self.parse(e) + (e.get('output', ''),) for e in db]
        counts = collections.Counter(t[0] for t in tus)

        deps = subprocess.run(['ninja', '-C', self.bld, '-t', 'deps'], capture_output=True, text=True).stdout
        for line in deps.splitlines():
            p = line.strip()
            if line.startswith((' ', '\t')) and p.startswith(self.bld + '/') and os.path.isfile(p):
                self.add_generated(p)
        for d in self.cfg.get('extra_include_dirs', []):
            if d not in self.include_dirs:
                self.include_dirs.append(d)
        if self.cfg.get('copied_headers') and '*' not in self.include_dirs:
            self.include_dirs.append('*')
        if self.name == 'boost':  # header-only libs (mpl, fusion, ...) compile nothing but consumers need them
            for d, subdirs, _ in sorted(os.walk(os.path.join(self.src, 'libs'))):
                if os.path.basename(d) == 'include' and 'boost' in subdirs and self.map_path(d) not in self.include_dirs:
                    self.include_dirs.append(self.map_path(d))
        if self.gen and 'mcpp_generated' not in self.include_dirs:
            self.include_dirs.append('mcpp_generated')
        if counts and max(counts.values()) > 1 and '*' not in self.include_dirs:
            self.include_dirs.append('*')  # stubs #include sources root-relative

        if self.cfg.get('private_symbols'):
            hdr, n = self.private_symbols(db)
            self.gen['mcpp_generated/wf3p_private_symbols.h'] = hdr
            if 'mcpp_generated' not in self.include_dirs:
                self.include_dirs.append('mcpp_generated')
            tus = [(f, l, d, ['-include', 'wf3p_private_symbols.h'] + fl, o) for f, l, d, fl, o in tus]
            print(f'{self.name}: {n} private symbols prefixed')

        units = []
        for src_abs, lang, defs, flags, out in tus:
            path = self.map_path(src_abs)
            if path.startswith('mcpp_generated/'):
                self.add_generated(src_abs)
            elif counts[src_abs] > 1:  # one stub per variant, named after its CMake target dir
                variant = re.search(r'CMakeFiles/([^/]+)\.dir/', out).group(1)
                rel = os.path.relpath(src_abs, self.src)
                path = f'mcpp_generated/variants/{variant}/{rel}'
                self.gen[path] = f'#include "{rel}"\n'
            units.append((path, lang, defs, flags))

        common_defs = [d for d in units[0][2] if all(d in u[2] for u in units)]
        common_flags = {}
        for lang in ('c', 'cxx', 'asm'):
            us = [u for u in units if u[1] == lang]
            common_flags[lang] = [f for f in us[0][3] if all(f in u[3] for u in us)] if us else []
        keyed = {}  # language only matters when non-define flags differ, so C and C++ siblings fold together
        for path, lang, defs, flags in units:
            extra = tuple(f for f in flags if f not in common_flags[lang])
            keyed[path] = (lang if extra else None, tuple(d for d in defs if d not in common_defs), extra)
        return self.emit(units, common_defs, common_flags, self.fold(keyed))

    @staticmethod
    def cmake_target(e):
        m = re.search(r'CMakeFiles/([^/]+)\.dir/', e.get('output', ''))
        return m.group(1) if m else None

    def private_symbols(self, db):
        want = {os.path.join(self.src, f) for f in self.cfg.get('private_symbols', [])}
        objs = [os.path.join(e['directory'], e['output']) for e in db if os.path.normpath(e['file']) in want]
        nm = glob.glob(os.path.join(TOOLCHAIN, 'registry/data/xpkgs/xim-x-llvm/*/bin/llvm-nm'))[-1]
        syms = sorted({l.split()[-1] for o in objs for l in subprocess.run(
            [nm, '--defined-only', '--extern-only', o], capture_output=True, text=True, check=True).stdout.splitlines()})
        pre = f'{NS}_{self.name}_'
        return f'// generated: private copies of {len(want)} bundled sources\n#pragma once\n' + \
               ''.join(f'#define {x} {pre}{x}\n' for x in syms), len(syms)

    def fold(self, keyed):
        tree = lambda: collections.defaultdict(tree)
        root = tree()
        for path in keyed:
            node = root
            for part in path.split('/'):
                node = node[part]
        out = []
        def keys_under(prefix):
            return {k for p, k in keyed.items() if p.startswith(prefix + '/')}
        def walk(node, prefix):
            ks = keys_under(prefix)
            if len(ks) == 1:
                out.append((prefix + '/**', ks.pop()))
                return
            for name, child in sorted(node.items()):
                p = f'{prefix}/{name}'
                if p in keyed:
                    out.append((p, keyed[p]))
                else:
                    walk(child, p)
        for top, child in sorted(root.items()):
            walk(child, top)
        return [(g, k) for g, k in out if k[1] or k[2]]

    def emit(self, units, common_defs, common_flags, flag_globs):
        url, sha = upstream(self.name)
        ver = self.cfg['version']
        L = []
        w = L.append
        w(f'-- GENERATED by third_party/refbuild/gen_mcpp.py from the step-0 CMake reference build.')
        w(f'-- Do not edit; regenerate. {len(units)} TUs, {len(self.gen)} generated files.')
        w('package = {')
        w(f'    spec = "1", namespace = "{NS}", name = "{self.name}",')
        w(f'    description = "{self.name} {ver} (WorldForge port, generated from its CMake build)",')
        w(f'    licenses = {{"see upstream"}}, repo = "{url}", type = "package",')
        w('    xpm = { linux = { ["%s"] = { url = { GLOBAL = "%s" }, sha256 = "%s" } } },' % (ver, url, sha))
        w('    mcpp = {')
        w(f'        language = "c++23", import_std = false, c_standard = "{self.cfg.get("c_standard", "c11")}",')
        licenses = ['*/{LICENSE,COPYING,COPYRIGHT,NOTICE}*'] + self.cfg.get('license_files', [])
        w('        license_files = { ' + ', '.join(lua_str(f) for f in licenses) + ' },')
        w('        include_dirs = {')
        for d in self.include_dirs:
            w(f'            {lua_str(d)},')
        w('        },')
        if common_defs:
            w('        defines = { ' + ', '.join(lua_str(d) for d in common_defs) + ' },')
        for lang, key in (('c', 'cflags'), ('cxx', 'cxxflags')):
            if common_flags[lang]:
                w(f'        {key} = {{ ' + ', '.join(lua_str(f) for f in common_flags[lang]) + ' },')
        if flag_globs:
            w('        flags = {')
            for glob, (lang, defs, flags) in flag_globs:
                parts = [f'glob = {lua_str(glob)}']
                if defs:
                    parts.append('defines = { ' + ', '.join(lua_str(d) for d in defs) + ' }')
                if flags:
                    k = 'cxxflags' if lang == 'cxx' else 'cflags'
                    parts.append(f'{k} = {{ ' + ', '.join(lua_str(f) for f in flags) + ' }')
                w('            { ' + ', '.join(parts) + ' },')
            w('        },')
        w('        sources = {')
        for path, *_ in sorted(units):
            w(f'            {lua_str(path)},')
        w('        },')
        if self.cfg.get('deploy'):
            w('        runtime = { deploy = {')
            for root, path, to, rename in self.cfg['deploy']:
                src = self.add_generated(os.path.join(self.bld, path)) if root == 'build' else path
                name = f', name = {lua_str(rename)}' if rename else ''
                w(f'            {{ from = {lua_str(src)}, to = {lua_str(to)}{name} }},')
            w('        } },')
        if self.gen:
            w('        generated_files = {')
            for k in sorted(self.gen):
                w(f'            [{lua_str(k)}] = {lua_str(self.gen[k])},')
            w('        },')
        w(f'        targets = {{ ["{self.name}"] = {{ kind = "lib" }} }},')
        w('        deps = { ' + ', '.join(f'["{k}"] = "{v}"' for k, v in self.cfg['deps'].items()) + ' },')
        w('    },')
        w('}')
        out = os.path.join(REPO, 'third_party/index/pkgs/w', f'{NS}.{self.name}.lua')
        os.makedirs(os.path.dirname(out), exist_ok=True)
        open(out, 'w').write('\n'.join(L) + '\n')
        print(f'{self.name}: {len(units)} TUs, {len(self.gen)} generated files, '
              f'{len(self.include_dirs)} include dirs, {len(flag_globs)} flag globs -> {os.path.relpath(out, REPO)}')


if __name__ == '__main__':
    for p in sys.argv[1:] or PKGS:
        Pkg(p).generate()
