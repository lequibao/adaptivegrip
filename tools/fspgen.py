#!/usr/bin/env python3
"""
fspgen.py - generate the FSP configuration headers (ra_cfg/fsp_cfg/**.h) from the module-description XML files
shipped inside the FSP packs, without the RA Smart Configurator GUI.

The pack XMLs describe each generated header as a <config path="fsp_cfg/..."> element containing <property>
elements (each with <option id value> children and a default option) and a <content> template with
${property.id} placeholders. RASC substitutes the selected option's value into the template. This script does the
same with the defaults, overridden by a JSON file of {property_id: option_id_or_literal}.

Usage:
    python tools/fspgen.py --packs .tools/fsp/unpacked --out firmware/port/ra6t3/ra_cfg \
        --overrides firmware/port/ra6t3/fsp_overrides.json --modules r_gpt r_gpt_three_phase r_adc ...

The BSP headers (bsp_cfg.h, bsp_mcu_family_cfg.h, bsp_mcu_device_cfg.h, bsp_mcu_device_pn_cfg.h, board_cfg.h,
bsp_clock_cfg.h) come from the MCU pack, the board pack and the common BSP XML of the main pack; they are always
generated. Unresolved placeholders are reported and left in place so the compiler points at them.
"""
import argparse
import glob
import json
import os
import re
import sys
import xml.etree.ElementTree as ET

PLACEHOLDER = re.compile(r"\$\{([^}]+)\}")


def load_xml(path):
    try:
        return ET.parse(path).getroot()
    except ET.ParseError as e:
        print(f"warning: cannot parse {path}: {e}", file=sys.stderr)
        return None


def collect_properties(root, props, options):
    """Register every <property> (id -> default option id) and <option> (id -> value) in the tree."""
    for prop in root.iter("property"):
        pid = prop.get("id")
        if pid is None:
            continue
        default = prop.get("default")
        opts = prop.findall("option")
        if opts:
            for o in opts:
                oid = o.get("id")
                if oid is not None:
                    options[oid] = o.get("value", "")
            props.setdefault(pid, default if default is not None else (opts[0].get("id") if opts else ""))
        else:
            # free text property: default is the literal value
            props.setdefault(pid, default if default is not None else "")


def resolve(value, props, options, overrides, depth=0):
    """Resolve a property id to its literal value."""
    if depth > 20:
        return None
    if value in overrides:
        v = overrides[value]
        # an override may be an option id or a literal
        if v in options:
            return substitute(options[v], props, options, overrides, depth + 1)
        return str(v)
    if value in props:
        sel = props[value]
        if sel in options:
            return substitute(options[sel], props, options, overrides, depth + 1)
        return substitute(str(sel), props, options, overrides, depth + 1)
    if value in options:
        return substitute(options[value], props, options, overrides, depth + 1)
    if value.startswith("interface."):
        # "interface.X.Y" placeholders count module instances providing that interface; 1 when we use it.
        name = value.split(".")[-1]
        return "1" if name in resolve.used else "0"
    return None


def substitute(text, props, options, overrides, depth=0):
    unresolved = []

    def repl(m):
        key = m.group(1)
        r = resolve(key, props, options, overrides, depth)
        if r is None:
            unresolved.append(key)
            return m.group(0)
        return r

    out = PLACEHOLDER.sub(repl, text)
    substitute.unresolved.extend(unresolved)
    return out


substitute.unresolved = []
resolve.used = set()


FM_TAG = re.compile(r"\[(#if|#elseif|#else|/#if)([^\]]*)\]")


def fm_eval(expr):
    """Evaluate a FreeMarker condition after ${} substitution (numbers, strings, comparisons, and/or/not)."""
    e = expr.strip()
    e = e.replace("&&", " and ").replace("||", " or ")
    e = re.sub(r"!(?!=)", " not ", e)
    if not re.fullmatch(r"[0-9A-Za-z_ ()<>=!\"'.+\-*/andort]*", e):
        raise ValueError(f"unsupported FreeMarker expression: {expr}")
    try:
        return bool(eval(e, {"__builtins__": {}}, {}))  # noqa: S307 - vetted character set, pack-local data
    except Exception as ex:  # pragma: no cover
        raise ValueError(f"cannot evaluate FreeMarker expression '{expr}': {ex}") from ex


def fm_render(text):
    """Resolve [#if ...] blocks (nesting supported)."""
    out = []
    stack = []          # each entry: [taken_any, currently_emitting]
    pos = 0
    for m in FM_TAG.finditer(text):
        emitting = all(frame[1] for frame in stack)
        if emitting:
            out.append(text[pos:m.start()])
        pos = m.end()
        tag, arg = m.group(1), m.group(2)
        if tag == "#if":
            parent = all(frame[1] for frame in stack)
            cond = fm_eval(arg) if parent else False
            stack.append([cond, cond])
        elif tag == "#elseif":
            frame = stack[-1]
            parent = all(f[1] for f in stack[:-1])
            if frame[0] or not parent:
                frame[1] = False
            else:
                cond = fm_eval(arg)
                frame[0] = cond
                frame[1] = cond
        elif tag == "#else":
            frame = stack[-1]
            parent = all(f[1] for f in stack[:-1])
            frame[1] = (not frame[0]) and parent
            frame[0] = True
        elif tag == "/#if":
            stack.pop()
    if all(frame[1] for frame in stack):
        out.append(text[pos:])
    return "".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--packs", required=True, help="directory with the unpacked FSP packs")
    ap.add_argument("--out", required=True, help="output directory (ra_cfg)")
    ap.add_argument("--overrides", help="JSON {property_id: option_id | literal}")
    ap.add_argument("--modules", nargs="*", default=[], help="driver module names, e.g. r_gpt r_adc")
    ap.add_argument("--mcu", default="ra6t3")
    ap.add_argument("--part", default="R7FA6T3BB3CFM")
    ap.add_argument("--board", default="ra6t3_fpb")
    ap.add_argument("--version", default="*", help="FSP pack version to use when several are unpacked (e.g. 5.4.0)")
    ap.add_argument("--list", action="store_true", help="list generated paths and exit")
    ap.add_argument("--used", nargs="*", default=[], help="peripherals in use (interface.peripheral.X -> 1), e.g. gpt1 adc0 sci0")
    args = ap.parse_args()

    overrides = {}
    if args.overrides:
        with open(args.overrides, encoding="utf-8") as f:
            overrides = json.load(f)
    used = set(args.used)
    resolve.used = used

    xml_files = []
    v = args.version
    main_pack = sorted(glob.glob(os.path.join(args.packs, f"Renesas.RA.{v}")))[-1]
    mcu_pack = sorted(glob.glob(os.path.join(args.packs, f"Renesas.RA_mcu_{args.mcu}.{v}")))[-1]
    board_pack = sorted(glob.glob(os.path.join(args.packs, f"Renesas.RA_board_{args.board}.{v}")))[-1]
    print(f"using {os.path.basename(main_pack)}, {os.path.basename(mcu_pack)}, {os.path.basename(board_pack)}", file=sys.stderr)
    md = ".module_descriptions"
    # BSP: common, mcu family, device, board
    xml_files += glob.glob(os.path.join(main_pack, md, "Renesas##BSP##*.xml"))
    xml_files += glob.glob(os.path.join(main_pack, md, "Renesas##Common##all##fsp_common####*.xml"))
    for xf in glob.glob(os.path.join(mcu_pack, md, f"Renesas##BSP##{args.mcu}##*.xml")):
        base = os.path.basename(xf)
        if "##device##" in base and (args.part not in base) and ("##device####" not in base):
            continue  # another part number of the same family
        xml_files.append(xf)
    xml_files += glob.glob(os.path.join(board_pack, md, "*.xml"))
    for m in args.modules:
        found = glob.glob(os.path.join(main_pack, md, f"Renesas##HAL Drivers##all##{m}####*.xml"))
        if not found:
            print(f"warning: no module description for {m}", file=sys.stderr)
        xml_files += found

    roots = []
    props, options = {}, {}
    for xf in xml_files:
        root = load_xml(xf)
        if root is None:
            continue
        roots.append((xf, root))
        collect_properties(root, props, options)

    generated = {}
    for xf, root in roots:
        for cfg in root.iter("config"):
            path = cfg.get("path")
            content = cfg.find("content")
            if path is None or content is None or content.text is None:
                continue
            if path.endswith("bsp_pin_cfg.h"):
                continue  # pin configuration is hand written (ra_cfg/fsp_cfg/bsp/bsp_pin_cfg.h + ra_gen/pin_data.c)
            substitute.unresolved = []
            text = substitute(content.text, props, options, overrides)
            try:
                text = fm_render(text)
            except ValueError as ex:
                print(f"warning: {path}: {ex}", file=sys.stderr)
            if path in generated:
                generated[path] += "\n" + text
            else:
                generated[path] = text
            if substitute.unresolved:
                print(f"unresolved in {path}: {sorted(set(substitute.unresolved))}", file=sys.stderr)

    if args.list:
        for p in sorted(generated):
            print(p)
        return 0

    for path, text in generated.items():
        full = os.path.join(args.out, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        guard = re.sub(r"[^A-Za-z0-9]", "_", os.path.basename(path)).upper()
        body = text.strip("\n")
        with open(full, "w", encoding="utf-8", newline="\n") as f:
            f.write("/* generated by tools/fspgen.py from the FSP pack module descriptions - do not edit */\n")
            f.write(f"#ifndef {guard}\n#define {guard}\n")
            f.write(body + "\n")
            f.write(f"#endif /* {guard} */\n")
        print(f"wrote {full}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
