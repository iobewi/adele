// Strict, bounded JSON tokenization before conversion to JS numbers.
export const MAX_STATE_BYTES = 16 * 1024;
export const MAX_TIMED_BYTES = MAX_STATE_BYTES + 512;
const encoder = new TextEncoder();
const INTEGER_LIMIT = 9007199254740991n;
type Parsed = { value: unknown; rootSpans: Map<string, [number, number]> };

export function parseStrict(text: string, limit: number): Parsed {
    if (text.length > limit || encoder.encode(text).length > limit) throw Error("message size");
    let i = 0;
    const rootSpans = new Map<string, [number, number]>();
    function ws() {
        while (i < text.length && " \t\r\n".includes(text[i])) i++;
    }
    function consume(c: string) {
        ws();
        if (text[i] !== c) throw Error("JSON syntax");
        i++;
    }
    function string(): string {
        const start = i++;
        while (i < text.length) {
            const c = text[i++];
            if (c === '"') return JSON.parse(text.slice(start, i)) as string;
            if (c === "\\") i++;
            else if (c.charCodeAt(0) < 32) throw Error("control character");
        }
        throw Error("unterminated string");
    }
    function value(depth: number): unknown {
        if (depth > 64) throw Error("JSON depth");
        ws();
        switch (text[i]) {
            case '"': return string();
            case "{": {
                i++;
                const obj: Record<string, unknown> = Object.create(null);
                const keys = new Set<string>();
                ws();
                if (text[i] === "}") { i++; return obj; }
                while (true) {
                    ws();
                    if (text[i] !== '"') throw Error("object key");
                    const key = string();
                    if (keys.has(key)) throw Error("duplicate key");
                    keys.add(key);
                    consume(":");
                    ws();
                    const start = i;
                    obj[key] = value(depth + 1);
                    if (depth === 0) rootSpans.set(key, [start, i]);
                    ws();
                    if (text[i] === "}") { i++; return obj; }
                    consume(",");
                }
            }
            case "[": {
                i++;
                const arr: unknown[] = [];
                ws();
                if (text[i] === "]") { i++; return arr; }
                while (true) {
                    arr.push(value(depth + 1));
                    ws();
                    if (text[i] === "]") { i++; return arr; }
                    consume(",");
                }
            }
            default: {
                for (const [literal, result] of [["null", null], ["true", true], ["false", false]] as const) {
                    if (text.startsWith(literal, i)) { i += literal.length; return result; }
                }
                const m = /^-?(?:0|[1-9][0-9]*)/.exec(text.slice(i));
                if (!m) throw Error("JSON token");
                const token = m[0];
                if (token === "-0" || token.length > 17) throw Error("noncanonical integer");
                const big = BigInt(token);
                if (big < -INTEGER_LIMIT || big > INTEGER_LIMIT) throw Error("integer range");
                i += token.length;
                // The enclosing grammar rejects a fractional/exponent suffix or leading zero.
                return Number(big);
            }
        }
    }
    const result = value(0);
    ws();
    if (i !== text.length) throw Error("trailing data");
    return { value: result, rootSpans };
}
