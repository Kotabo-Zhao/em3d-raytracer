"""扫描 src3/*.c 的宽字符串字面量, 把缺失的中文字符补进 app.c 的 CHARSET。"""
import re, glob, io

LIT = re.compile(r'L"((?:[^"\\]|\\.)*)"')

chars = set()
for f in glob.glob('src3/*.c'):
    s = io.open(f, encoding='utf-8').read()
    for lit in LIT.findall(s):
        for ch in lit:
            if ord(ch) > 127:
                chars.add(ch)

path = 'src3/app.c'
app = io.open(path, encoding='utf-8').read()
m = re.search(r'(static const wchar_t \*CHARSET =)(.*?);', app, re.S)
if not m:
    raise SystemExit('CHARSET not found')

have = set()
for lit in LIT.findall(m.group(2)):
    have |= set(lit)

missing = sorted(chars - have)
if missing:
    extra = ''.join(missing)
    block = m.group(2).rstrip()
    for i in range(0, len(extra), 40):
        block += '\n    L"' + extra[i:i+40] + '"'
    app = app[:m.start(2)] + block + app[m.end(2):]
    io.open(path, 'w', encoding='utf-8', newline='\n').write(app)

print('cjk_used=%d cjk_had=%d added=%d' % (len(chars), len(have), len(missing)))
print('codepoints=' + ','.join('U+%04X' % ord(c) for c in missing))