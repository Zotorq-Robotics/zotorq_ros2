#!/usr/bin/env python3
"""Generate C++ and Python enums from a YAML definition file."""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Dict, List, Optional, Tuple

try:
    import yaml
except ImportError:  # pragma: no cover - depends on the target system
    print("error: PyYAML is required (e.g. sudo apt install python3-yaml)", file=sys.stderr)
    raise SystemExit(2)

NAME_PATTERN = re.compile(r"^[A-Z][A-Z0-9_]*$")
SECTION_NAME_PATTERN = re.compile(r"^[a-z][a-z0-9_]*$")
NAMESPACE_PATTERN = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*(::[A-Za-z_][A-Za-z0-9_]*)*$")

# YAML `type` -> (C++ type, min value, max value)
INTEGER_TYPES: Dict[str, Tuple[str, int, int]] = {
    "int8": ("std::int8_t", -(2**7), 2**7 - 1),
    "uint8": ("std::uint8_t", 0, 2**8 - 1),
    "int16": ("std::int16_t", -(2**15), 2**15 - 1),
    "uint16": ("std::uint16_t", 0, 2**16 - 1),
    "int32": ("std::int32_t", -(2**31), 2**31 - 1),
    "uint32": ("std::uint32_t", 0, 2**32 - 1),
    "int64": ("std::int64_t", -(2**63), 2**63 - 1),
    "uint64": ("std::uint64_t", 0, 2**64 - 1),
}


META_KEYS = {"version", "namespace"}
SECTION_KEYS = {"type", "items", "attributes"}
ITEM_KEYS = {"name", "value", "desc"}
ATTRIBUTE_KEYS = {"ref"}
# 属性名不得与条目键或生成的函数名冲突（V2）
RESERVED_ATTRIBUTE_NAMES = {"name", "value", "desc", "description", "from_int"}
# 目录模式下聚合头文件与聚合模块占用的文件名（V8）
RESERVED_STEMS = {"enums"}


@dataclass(frozen=True)
class SectionSpec:
    name: str
    cpp_type: str
    min_value: int
    max_value: int
    # 条目属性的声明：(属性名, 被引用段名)，按 YAML 中的顺序
    attributes: Tuple[Tuple[str, str], ...] = ()


@dataclass(frozen=True)
class Entry:
    name: str
    value: int
    desc: str
    # 条目的属性取值：(属性名, 被引用段的条目名)，顺序与段的声明相同
    attrs: Tuple[Tuple[str, str], ...] = ()


@dataclass(frozen=True)
class Section:
    spec: SectionSpec
    entries: List[Entry]


@dataclass(frozen=True)
class Definition:
    namespace: str
    sections: List[Section]


@dataclass(frozen=True)
class RefTarget:
    """被引用段在生成代码中的写法。"""

    section: str
    # 全限定的 C++ 类型，如 ::zotorq_fault_codes::common::level
    cpp_type: str
    # 被引用段在其他文件中时须包含的头文件；同一文件时为 None
    include: Optional[str]
    # 被引用段在其他文件中时 Python 的相对导入模块（如 ..common）；同一文件时为 None
    py_import: Optional[str]
    # 聚合模块中被引用段所在子模块的名称
    py_module: str


@dataclass(frozen=True)
class MergedSection:
    spec: SectionSpec
    entries: List[Entry]
    # (child namespace, YAML stem, entries contributed by that file)
    owners: List[Tuple[str, str, List[Entry]]]


def _fail(message: str) -> None:
    print(f"error: {message}", file=sys.stderr)
    raise SystemExit(1)


def _fail_rule(path: Path, where: str, rule: str, message: str) -> None:
    """条目属性相关的校验失败：指明文件、位置与违反的规则编号。"""
    _fail(f"{path.name}: {where}: {message} [{rule}]")


def _parse_attributes(raw: dict, section: str, path: Path) -> Tuple[Tuple[str, str], ...]:
    """解析段内可选的 attributes 声明（V1–V3）。"""
    if "attributes" not in raw:
        return ()
    where = f"{section}.attributes"
    declared = raw["attributes"]
    if not isinstance(declared, dict) or not declared:
        _fail_rule(path, where, "V1", "'attributes' must be a non-empty mapping")

    attributes: List[Tuple[str, str]] = []
    for attr, decl in declared.items():
        attr_where = f"{where}.{attr}"
        if not isinstance(attr, str) or not SECTION_NAME_PATTERN.match(attr):
            _fail_rule(
                path, attr_where, "V1",
                f"attribute name must match {SECTION_NAME_PATTERN.pattern}",
            )
        if attr in RESERVED_ATTRIBUTE_NAMES:
            _fail_rule(
                path, attr_where, "V2",
                f"attribute name '{attr}' is reserved "
                f"({', '.join(sorted(RESERVED_ATTRIBUTE_NAMES))})",
            )
        if not isinstance(decl, dict):
            _fail_rule(
                path, attr_where, "V3",
                "attribute declaration must be a mapping {ref: <section>}",
            )
        unknown = sorted(str(key) for key in set(decl) - ATTRIBUTE_KEYS)
        if unknown:
            _fail_rule(
                path, attr_where, "V3",
                f"unknown keys: {', '.join(unknown)} "
                f"(allowed: {', '.join(sorted(ATTRIBUTE_KEYS))})",
            )
        ref = decl.get("ref")
        if not isinstance(ref, str):
            _fail_rule(path, attr_where, "V3", "'ref' must be a section name (string)")
        attributes.append((attr, ref))
    return tuple(attributes)


def _check_generated_names(definition: Definition, path: Path) -> None:
    """生成的属性函数名不得与同一文件中的段名、被引用段名或其他生成的函数名相同（V2）。"""
    taken = {"to_string", "description", "to_underlying"}
    for section in definition.sections:
        name = section.spec.name
        taken.update({name, f"{name}_from_int", f"{name}_name", f"{name}_description"})
    for section in definition.sections:
        taken.update(ref for _, ref in section.spec.attributes)

    attribute_functions: Dict[str, str] = {}
    for section in definition.sections:
        for attr, _ in section.spec.attributes:
            where = f"{section.spec.name}.attributes.{attr}"
            for generated in (f"{attr}_of", f"{section.spec.name}_{attr}"):
                if generated in taken:
                    _fail_rule(
                        path, where, "V2",
                        f"generated function '{generated}' clashes with a section or "
                        "another generated name in the same file",
                    )
            raw_lookup = f"{section.spec.name}_{attr}"
            if raw_lookup in attribute_functions:
                _fail_rule(
                    path, where, "V2",
                    f"generated function '{raw_lookup}' is also generated for "
                    f"'{attribute_functions[raw_lookup]}'",
                )
            attribute_functions[raw_lookup] = where


def _cpp_literal(text: str) -> str:
    escaped = (
        text.replace("\\", "\\\\")
        .replace('"', '\\"')
        .replace("\n", "\\n")
        .replace("\r", "\\r")
        .replace("\t", "\\t")
    )
    return f'"{escaped}"'


def _parse_entries(raw: object, spec: SectionSpec, path: Path) -> List[Entry]:
    where = f"{spec.name}.items"
    if not isinstance(raw, list) or not raw:
        _fail(f"'{where}' must be a non-empty list")

    min_value, max_value = spec.min_value, spec.max_value
    entries: List[Entry] = []
    seen_names: Dict[str, int] = {}
    seen_values: Dict[int, str] = {}

    for index, item in enumerate(raw):
        item_where = f"{where}[{index}]"
        if not isinstance(item, dict):
            _fail(f"{item_where} must be a mapping with 'name' and 'value'")

        name = item.get("name")
        value = item.get("value")
        desc = item.get("desc", "")

        if not isinstance(name, str) or not NAME_PATTERN.match(name):
            _fail(f"{item_where}.name must match {NAME_PATTERN.pattern}")
        if not isinstance(value, int) or isinstance(value, bool):
            _fail(f"{item_where}.value must be an integer")
        if not min_value <= value <= max_value:
            _fail(
                f"{item_where}.value {value} is out of range "
                f"[{min_value}, {max_value}] for type '{spec.cpp_type}'"
            )
        if not isinstance(desc, str):
            _fail(f"{item_where}.desc must be a string")
        if name in seen_names:
            _fail(f"'{where}' contains duplicate name '{name}'")
        if value in seen_values:
            _fail(
                f"'{where}' contains duplicate value {value} "
                f"('{seen_values[value]}' and '{name}')"
            )

        # V6：条目只允许 name、value、desc 与所在段声明的属性名
        allowed = ITEM_KEYS | {attr for attr, _ in spec.attributes}
        unknown = sorted(str(key) for key in set(item) - allowed)
        if unknown:
            _fail_rule(
                path, item_where, "V6",
                f"unknown keys: {', '.join(unknown)} (allowed: {', '.join(sorted(allowed))})",
            )
        attrs: List[Tuple[str, str]] = []
        for attr, _ in spec.attributes:
            if attr not in item:
                _fail_rule(path, item_where, "V5", f"missing attribute '{attr}'")
            attr_value = item[attr]
            if not isinstance(attr_value, str):
                _fail_rule(
                    path, f"{item_where}.{attr}", "V5",
                    "attribute value must be an item name of the referenced section",
                )
            attrs.append((attr, attr_value))

        seen_names[name] = value
        seen_values[value] = name
        entries.append(Entry(name=name, value=value, desc=desc, attrs=tuple(attrs)))

    return entries


def load_definition(path: Path) -> Definition:
    if not path.is_file():
        _fail(f"input file '{path}' does not exist")

    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        _fail(f"failed to parse '{path}': {exc}")

    if not isinstance(data, dict):
        _fail(f"'{path}' must contain a YAML mapping at the top level")

    version = data.get("version", 1)
    if version != 1:
        _fail(f"unsupported schema version {version!r} (only version 1 is supported)")

    namespace = data.get("namespace", "")
    if namespace is None:
        namespace = ""
    if not isinstance(namespace, str) or (namespace and not NAMESPACE_PATTERN.match(namespace)):
        _fail(f"invalid C++ namespace {namespace!r}")

    raw_sections = {key: value for key, value in data.items() if key not in META_KEYS}
    if not raw_sections:
        _fail(
            f"'{path}' defines no sections "
            "(expected at least one top-level key such as 'api_id')"
        )

    sections: List[Section] = []
    for name, raw in raw_sections.items():
        if not SECTION_NAME_PATTERN.match(name):
            _fail(f"section name '{name}' must match {SECTION_NAME_PATTERN.pattern}")
        if not isinstance(raw, dict):
            _fail(f"section '{name}' must be a mapping with 'type' and 'items'")
        unknown = sorted(set(raw) - SECTION_KEYS)
        if unknown:
            _fail(
                f"section '{name}' contains unknown keys: {', '.join(unknown)} "
                f"(allowed: {', '.join(sorted(SECTION_KEYS))})"
            )
        if "type" not in raw:
            _fail(f"section '{name}' is missing 'type' ({', '.join(INTEGER_TYPES)})")
        if "items" not in raw:
            _fail(f"section '{name}' is missing 'items'")

        yaml_type = raw["type"]
        if not isinstance(yaml_type, str) or yaml_type not in INTEGER_TYPES:
            _fail(
                f"section '{name}'.type {yaml_type!r} is not supported "
                f"(supported: {', '.join(INTEGER_TYPES)})"
            )

        cpp_type, min_value, max_value = INTEGER_TYPES[yaml_type]
        spec = SectionSpec(
            name=name,
            cpp_type=cpp_type,
            min_value=min_value,
            max_value=max_value,
            attributes=_parse_attributes(raw, name, path),
        )
        sections.append(Section(spec=spec, entries=_parse_entries(raw["items"], spec, path)))

    definition = Definition(namespace=namespace, sections=sections)
    _check_generated_names(definition, path)
    return definition


@dataclass(frozen=True)
class _Loaded:
    """已读取的一个 YAML 文件及其在生成物中的位置。"""

    path: Path
    definition: Definition  # namespace 已为全限定命名空间
    child_module: str


def _resolve_references(
    loaded: List[_Loaded], header_prefix: Optional[str]
) -> Dict[Tuple[Path, str], Dict[str, RefTarget]]:
    """核对条目属性的引用（V4、V5），返回 (文件, 段) → {属性名: 被引用段}。

    header_prefix 为 None 时不允许跨文件引用（单文件模式，或目录模式未给出父命名空间）。
    """
    owners: Dict[str, List[Tuple[_Loaded, Section]]] = {}
    for item in loaded:
        for section in item.definition.sections:
            owners.setdefault(section.spec.name, []).append((item, section))

    resolved: Dict[Tuple[Path, str], Dict[str, RefTarget]] = {}
    for item in loaded:
        for section in item.definition.sections:
            if not section.spec.attributes:
                continue
            targets: Dict[str, RefTarget] = {}
            for attr, ref in section.spec.attributes:
                where = f"{section.spec.name}.attributes.{attr}"
                if ref == section.spec.name:
                    _fail_rule(item.path, where, "V4", f"section '{ref}' cannot reference itself")
                candidates = owners.get(ref, [])
                if not candidates:
                    scope = "in the same file" if header_prefix is None else "in the config dir"
                    _fail_rule(
                        item.path, where, "V4",
                        f"referenced section '{ref}' is not defined {scope}",
                    )
                if len(candidates) > 1:
                    files = ", ".join(owner.path.name for owner, _ in candidates)
                    _fail_rule(
                        item.path, where, "V4",
                        f"referenced section '{ref}' must be defined by exactly one file "
                        f"(found in {files})",
                    )
                owner, target = candidates[0]
                if target.spec.attributes:
                    _fail_rule(
                        item.path, where, "V4",
                        f"referenced section '{ref}' declares attributes itself "
                        "(chained references are not allowed)",
                    )
                same_file = owner.path == item.path
                if not same_file and header_prefix is None:
                    _fail_rule(
                        item.path, where, "V4",
                        f"referenced section '{ref}' is in '{owner.path.name}'; references to "
                        "other files require directory mode with --parent-namespace",
                    )
                names = {entry.name for entry in target.entries}
                for index, entry in enumerate(section.entries):
                    value = dict(entry.attrs)[attr]
                    if value not in names:
                        _fail_rule(
                            item.path, f"{section.spec.name}.items[{index}].{attr}", "V5",
                            f"'{value}' is not an item of section '{ref}'",
                        )
                namespace = owner.definition.namespace
                targets[attr] = RefTarget(
                    section=ref,
                    cpp_type=f"::{namespace}::{ref}" if namespace else f"::{ref}",
                    include=None if same_file else f"{header_prefix}/{owner.path.stem}.hpp",
                    py_import=None if same_file else f"..{owner.child_module}",
                    py_module=owner.child_module,
                )
            resolved[(item.path, section.spec.name)] = targets
    return resolved


def _render_cpp_enum(spec: SectionSpec, entries: List[Entry]) -> List[str]:
    lines = [f"enum class {spec.name} : {spec.cpp_type} {{"]
    for entry in entries:
        lines.append(f"  {entry.name} = {entry.value},")
    lines.append("};")
    lines.append("")
    return lines


def _render_cpp_to_string(spec: SectionSpec, entries: List[Entry]) -> List[str]:
    lines = [
        f"constexpr std::string_view to_string({spec.name} value) noexcept {{",
        "  switch (value) {",
    ]
    for entry in entries:
        lines.append(f'    case {spec.name}::{entry.name}: return "{entry.name}";')
    lines.append("  }")
    lines.append(f'  return "INVALID_{spec.name.upper()}";')
    lines.append("}")
    lines.append("")
    return lines


def _render_cpp_description(spec: SectionSpec, entries: List[Entry]) -> List[str]:
    lines = [
        f"constexpr std::string_view description({spec.name} value) noexcept {{",
        "  switch (value) {",
    ]
    for entry in entries:
        lines.append(
            f"    case {spec.name}::{entry.name}: return {_cpp_literal(entry.desc)};"
        )
    lines.append("  }")
    lines.append('  return "";')
    lines.append("}")
    lines.append("")
    return lines


def _render_cpp_from_int(spec: SectionSpec, entries: List[Entry]) -> List[str]:
    lines = [
        f"constexpr std::optional<{spec.name}> {spec.name}_from_int("
        f"{spec.cpp_type} value) noexcept {{",
        "  switch (value) {",
    ]
    for entry in entries:
        lines.append(f"    case {entry.value}: return {spec.name}::{entry.name};")
    lines.append("  }")
    lines.append("  return std::nullopt;")
    lines.append("}")
    lines.append("")
    return lines


def _render_cpp_name_from_int(spec: SectionSpec) -> List[str]:
    lines = [
        f"constexpr std::string_view {spec.name}_name({spec.cpp_type} value) noexcept {{",
        f"  const auto parsed = {spec.name}_from_int(value);",
        f'  return parsed ? to_string(*parsed) : std::string_view{{"INVALID_{spec.name.upper()}"}};',
        "}",
        "",
    ]
    return lines


def _render_cpp_description_from_int(spec: SectionSpec) -> List[str]:
    lines = [
        f"constexpr std::string_view {spec.name}_description("
        f"{spec.cpp_type} value) noexcept {{",
        f"  const auto parsed = {spec.name}_from_int(value);",
        '  return parsed ? description(*parsed) : std::string_view{"unknown"};',
        "}",
        "",
    ]
    return lines


def _render_cpp_attribute_of(
    spec: SectionSpec, entries: List[Entry], attr: str, target: RefTarget
) -> List[str]:
    lines = [
        f"constexpr std::optional<{target.cpp_type}> {attr}_of({spec.name} value) noexcept {{",
        "  switch (value) {",
    ]
    for entry in entries:
        value = dict(entry.attrs)[attr]
        lines.append(f"    case {spec.name}::{entry.name}: return {target.cpp_type}::{value};")
    lines.append("  }")
    lines.append("  return std::nullopt;")
    lines.append("}")
    lines.append("")
    return lines


def _render_cpp_attribute_from_int(spec: SectionSpec, attr: str, target: RefTarget) -> List[str]:
    return [
        f"constexpr std::optional<{target.cpp_type}> {spec.name}_{attr}("
        f"{spec.cpp_type} value) noexcept {{",
        f"  const auto parsed = {spec.name}_from_int(value);",
        "  if (!parsed) {",
        "    return std::nullopt;",
        "  }",
        f"  return {attr}_of(*parsed);",
        "}",
        "",
    ]


def _includes_of(refs: Dict[str, Dict[str, RefTarget]]) -> List[str]:
    includes: List[str] = []
    for targets in refs.values():
        for target in targets.values():
            if target.include and target.include not in includes:
                includes.append(target.include)
    return includes


def render_cpp(
    definition: Definition,
    source_name: str,
    refs: Optional[Dict[str, Dict[str, RefTarget]]] = None,
) -> str:
    """refs：段名 → {属性名: 被引用段}；只含声明了属性的段。"""
    refs = refs or {}
    lines = [
        f"// Generated by zotorq_enum_generate from {source_name}.",
        "// Do not edit by hand; edit the YAML file and regenerate instead.",
        "#pragma once",
        "",
        "#include <cstdint>",
        "#include <optional>",
        "#include <string_view>",
        "#include <type_traits>",
        "",
    ]
    includes = _includes_of(refs)
    if includes:
        lines.extend(f'#include "{include}"' for include in includes)
        lines.append("")
    lines.extend([f"namespace {definition.namespace} {{", ""])

    for section in definition.sections:
        lines.extend(_render_cpp_enum(section.spec, section.entries))

    lines.extend(
        [
            "template <typename Enum>",
            "constexpr auto to_underlying(Enum value) noexcept -> std::underlying_type_t<Enum> {",
            "  return static_cast<std::underlying_type_t<Enum>>(value);",
            "}",
            "",
        ]
    )

    for section in definition.sections:
        lines.extend(_render_cpp_to_string(section.spec, section.entries))
        lines.extend(_render_cpp_description(section.spec, section.entries))
        lines.extend(_render_cpp_from_int(section.spec, section.entries))
        lines.extend(_render_cpp_name_from_int(section.spec))
        lines.extend(_render_cpp_description_from_int(section.spec))
        for attr, _ in section.spec.attributes:
            target = refs[section.spec.name][attr]
            lines.extend(_render_cpp_attribute_of(section.spec, section.entries, attr, target))
            lines.extend(_render_cpp_attribute_from_int(section.spec, attr, target))

    lines.append(f"}}  // namespace {definition.namespace}")
    lines.append("")
    return "\n".join(lines)


def _render_python_enum(spec: SectionSpec, entries: List[Entry]) -> List[str]:
    lines = [f"class {spec.name}(IntEnum):"]
    for entry in entries:
        lines.append(f"    {entry.name} = {entry.value}")
    lines.append("")
    lines.append("")
    return lines


def _render_python_desc(spec: SectionSpec, entries: List[Entry]) -> List[str]:
    lines = [f"{spec.name.upper()}_DESC: dict[int, str] = {{"]
    for entry in entries:
        literal = json.dumps(entry.desc, ensure_ascii=False)
        lines.append(f"    int({spec.name}.{entry.name}): {literal},")
    lines.append("}")
    lines.append("")
    lines.append("")
    return lines


def _render_python_name_helper(spec: SectionSpec) -> List[str]:
    docstring = "Return the enum name for the given value, or a placeholder if unknown."
    return [
        f"def {spec.name}_name(value: int) -> str:",
        f'    """{docstring}"""',
        "    try:",
        f"        return {spec.name}(value).name",
        "    except ValueError:",
        f'        return f"INVALID_{spec.name.upper()}({{value}})"',
        "",
        "",
    ]


def _render_python_description_helper(spec: SectionSpec) -> List[str]:
    return [
        f"def {spec.name}_description(value: int) -> str:",
        '    """Return the description for the given value, or "unknown" if unknown."""',
        f'    return {spec.name.upper()}_DESC.get(value, "unknown")',
        "",
        "",
    ]


def _render_python_attribute_table(
    spec: SectionSpec, entries: List[Entry], attr: str, target: RefTarget
) -> List[str]:
    lines = [f"{spec.name.upper()}_{attr.upper()}: dict[int, {target.section}] = {{"]
    for entry in entries:
        value = dict(entry.attrs)[attr]
        lines.append(f"    int({spec.name}.{entry.name}): {target.section}.{value},")
    lines.append("}")
    lines.append("")
    lines.append("")
    return lines


def _render_python_attribute_helper(spec: SectionSpec, attr: str, target: RefTarget) -> List[str]:
    return [
        f"def {spec.name}_{attr}(value: int) -> Optional[{target.section}]:",
        f'    """Return the {attr} of the given value, or None if unknown."""',
        f"    return {spec.name.upper()}_{attr.upper()}.get(value)",
        "",
        "",
    ]


def render_python(
    definition: Definition,
    source_name: str,
    refs: Optional[Dict[str, Dict[str, RefTarget]]] = None,
) -> str:
    """refs：段名 → {属性名: 被引用段}；只含声明了属性的段。"""
    refs = refs or {}
    lines = [
        f'"""Generated by zotorq_enum_generate from {source_name}. Do not edit."""',
        "",
        "# Keep `dict[int, str]` annotations unevaluated so this module imports on Python 3.7/3.8.",
        "from __future__ import annotations",
        "",
        "from enum import IntEnum",
    ]
    if refs:
        lines.append("from typing import Optional")
        imports: Dict[str, List[str]] = {}
        for targets in refs.values():
            for target in targets.values():
                if target.py_import:
                    names = imports.setdefault(target.py_import, [])
                    if target.section not in names:
                        names.append(target.section)
        if imports:
            lines.append("")
            for module in sorted(imports):
                lines.append(f"from {module} import {', '.join(sorted(imports[module]))}")
    lines.extend(["", ""])

    for section in definition.sections:
        lines.extend(_render_python_enum(section.spec, section.entries))

    for section in definition.sections:
        lines.extend(_render_python_desc(section.spec, section.entries))
        for attr, _ in section.spec.attributes:
            lines.extend(
                _render_python_attribute_table(
                    section.spec, section.entries, attr, refs[section.spec.name][attr]
                )
            )

    for section in definition.sections:
        lines.extend(_render_python_name_helper(section.spec))
        lines.extend(_render_python_description_helper(section.spec))
        for attr, _ in section.spec.attributes:
            lines.extend(
                _render_python_attribute_helper(section.spec, attr, refs[section.spec.name][attr])
            )

    return "\n".join(lines).rstrip("\n") + "\n"


def render_python_init(
    definition: Definition, package_name: str, module_name: str, source_name: str
) -> str:
    exported: List[str] = []
    for section in definition.sections:
        exported.append(section.spec.name)
        exported.append(f"{section.spec.name.upper()}_DESC")
        exported.append(f"{section.spec.name}_name")
        exported.append(f"{section.spec.name}_description")
        for attr, _ in section.spec.attributes:
            exported.append(f"{section.spec.name.upper()}_{attr.upper()}")
            exported.append(f"{section.spec.name}_{attr}")

    lines = [
        f'"""Generated package {package_name} from {source_name}. Do not edit."""',
        "",
        f"from .{module_name} import (",
    ]
    lines.extend(f"    {name}," for name in exported)
    lines.append(")")
    lines.append("")
    lines.append("__all__ = [")
    lines.extend(f'    "{name}",' for name in exported)
    lines.append("]")
    lines.append("")
    return "\n".join(lines)


def _merge_sections(definitions: List[Tuple[Path, Definition]]) -> List[MergedSection]:
    order: List[str] = []
    specs: Dict[str, SectionSpec] = {}
    owners_by_name: Dict[str, List[Tuple[str, str, List[Entry]]]] = {}
    entries_by_name: Dict[str, List[Entry]] = {}
    type_owner: Dict[str, Path] = {}
    value_owner: Dict[str, Dict[int, Tuple[Path, Entry]]] = {}

    for path, definition in definitions:
        child = definition.namespace
        for section in definition.sections:
            name = section.spec.name
            if name not in specs:
                order.append(name)
                specs[name] = section.spec
                owners_by_name[name] = []
                entries_by_name[name] = []
                type_owner[name] = path
                value_owner[name] = {}
            elif specs[name].cpp_type != section.spec.cpp_type:
                _fail(
                    f"section '{name}' must keep one type: '{type_owner[name].name}' uses "
                    f"{specs[name].cpp_type}, '{path.name}' uses {section.spec.cpp_type}"
                )
            elif specs[name].attributes != section.spec.attributes:
                _fail_rule(
                    path, name, "V7",
                    f"attribute declaration differs from '{type_owner[name].name}' "
                    "(names, order and referenced sections must match across files)",
                )
            owned: List[Entry] = []
            for entry in section.entries:
                previous = value_owner[name].get(entry.value)
                if previous is not None:
                    prev_path, prev_entry = previous
                    if (prev_entry.name, prev_entry.desc) == (entry.name, entry.desc):
                        if prev_entry.attrs != entry.attrs:
                            _fail_rule(
                                path, name, "V7",
                                f"duplicate item '{entry.name}' ({entry.value}) has attribute "
                                f"values different from '{prev_path.name}'",
                            )
                        continue
                    _fail(
                        f"section '{name}' value {entry.value} is '{prev_entry.name}' in "
                        f"'{prev_path.name}' but '{entry.name}' in '{path.name}'; values "
                        "must be unique across files for the flattened helpers"
                    )
                value_owner[name][entry.value] = (path, entry)
                entries_by_name[name].append(entry)
                owned.append(entry)
            if owned:
                owners_by_name[name].append((child, path.stem, owned))

    return [
        MergedSection(
            spec=specs[name], entries=entries_by_name[name], owners=owners_by_name[name]
        )
        for name in order
    ]


def _cpp_qualifier(namespace: str) -> str:
    return f"{namespace}::" if namespace else ""


def render_cpp_aggregate(
    sections: List[MergedSection],
    parent: str,
    sources: str,
    header_prefix: str,
    refs: Optional[Dict[str, RefTarget]] = None,
) -> str:
    """refs：被引用段名 → 被引用段；目录模式下被引用段只由一个文件定义（V4）。"""
    refs = refs or {}
    includes: List[str] = []
    for section in sections:
        for child, stem, _ in section.owners:
            include = f"{header_prefix}/{stem}.hpp"
            if include not in includes:
                includes.append(include)

    lines = [
        f"// Generated by zotorq_enum_generate from {sources}.",
        "// Do not edit by hand; edit the YAML files and regenerate instead.",
        "#pragma once",
        "",
        "#include <cstdint>",
    ]
    if any(section.spec.attributes for section in sections):
        lines.append("#include <optional>")
    lines.append("#include <string_view>")
    if includes:
        lines.append("")
        lines.extend(f'#include "{include}"' for include in includes)
    lines.extend(["", f"namespace {parent} {{", ""])

    for section in sections:
        name = section.spec.name
        upper = name.upper()
        cpp_type = section.spec.cpp_type

        lines.append(f"constexpr std::string_view {name}_name({cpp_type} value) noexcept {{")
        lines.append("  switch (value) {")
        for child, _, entries in section.owners:
            qualifier = _cpp_qualifier(child)
            for entry in entries:
                lines.append(
                    f"    case static_cast<{cpp_type}>({qualifier}{name}::{entry.name}):"
                    f" return {qualifier}to_string({qualifier}{name}::{entry.name});"
                )
        lines.extend(["  }", f'  return "INVALID_{upper}";', "}", ""])

        lines.append(
            f"constexpr std::string_view {name}_description({cpp_type} value) noexcept {{"
        )
        lines.append("  switch (value) {")
        for child, _, entries in section.owners:
            qualifier = _cpp_qualifier(child)
            for entry in entries:
                lines.append(
                    f"    case static_cast<{cpp_type}>({qualifier}{name}::{entry.name}):"
                    f" return {qualifier}description({qualifier}{name}::{entry.name});"
                )
        lines.extend(["  }", '  return "unknown";', "}", ""])

        for attr, ref in section.spec.attributes:
            target = refs[ref]
            lines.append(
                f"constexpr std::optional<{target.cpp_type}> {name}_{attr}("
                f"{cpp_type} value) noexcept {{"
            )
            lines.append("  switch (value) {")
            for child, _, entries in section.owners:
                qualifier = _cpp_qualifier(child)
                for entry in entries:
                    lines.append(
                        f"    case static_cast<{cpp_type}>({qualifier}{name}::{entry.name}):"
                        f" return {qualifier}{attr}_of({qualifier}{name}::{entry.name});"
                    )
            lines.extend(["  }", "  return std::nullopt;", "}", ""])

    lines.extend([f"}}  // namespace {parent}", ""])
    return "\n".join(lines)


def render_python_aggregate(
    sections: List[MergedSection], sources: str, refs: Optional[Dict[str, RefTarget]] = None
) -> str:
    """refs：被引用段名 → 被引用段。"""
    refs = refs or {}
    modules: List[str] = []
    for section in sections:
        for child, stem, _ in section.owners:
            module = _module_name(child or stem)
            if module not in modules:
                modules.append(module)

    lines = [
        f'"""Generated by zotorq_enum_generate from {sources}. Do not edit."""',
        "",
        "# Keep `dict[int, str]` annotations unevaluated so this module imports on Python 3.7/3.8.",
        "from __future__ import annotations",
        "",
    ]
    if any(section.spec.attributes for section in sections):
        lines.extend(["from typing import Optional", ""])
    lines.extend(
        [
            f"from . import {', '.join(modules)}",
            "",
            "",
            "def _names(enum) -> dict[int, str]:",
            "    return {int(member): member.name for member in enum}",
            "",
            "",
        ]
    )

    for section in sections:
        name = section.spec.name
        upper = name.upper()
        owners: List[str] = []
        for child, stem, _ in section.owners:
            module = _module_name(child or stem)
            if module not in owners:
                owners.append(module)
        lines.append(f"{upper}_NAME: dict[int, str] = {{")
        lines.extend(f"    **_names({module}.{name})," for module in owners)
        lines.extend(["}", "", f"{upper}_DESC: dict[int, str] = {{"])
        lines.extend(f"    **{module}.{upper}_DESC," for module in owners)
        lines.extend(["}", "", ""])
        for attr, ref in section.spec.attributes:
            target = refs[ref]
            lines.append(
                f"{upper}_{attr.upper()}: dict[int, {target.py_module}.{ref}] = {{"
            )
            lines.extend(f"    **{module}.{upper}_{attr.upper()}," for module in owners)
            lines.extend(["}", "", ""])

    for section in sections:
        name = section.spec.name
        upper = name.upper()
        lines.extend(
            [
                f"def {name}_name(value: int) -> str:",
                '    """Return the enum name for the given value, or a placeholder if unknown."""',
                f'    return {upper}_NAME.get(value, f"INVALID_{upper}({{value}})")',
                "",
                "",
                f"def {name}_description(value: int) -> str:",
                '    """Return the description for the given value, or "unknown" if unknown."""',
                f'    return {upper}_DESC.get(value, "unknown")',
                "",
                "",
            ]
        )
        for attr, ref in section.spec.attributes:
            target = refs[ref]
            lines.extend(
                [
                    f"def {name}_{attr}(value: int) -> Optional[{target.py_module}.{ref}]:",
                    f'    """Return the {attr} of the given value, or None if unknown."""',
                    f"    return {upper}_{attr.upper()}.get(value)",
                    "",
                    "",
                ]
            )
    return "\n".join(lines).rstrip("\n") + "\n"


def _emit(path: Path, content: str, check: bool) -> bool:
    if check:
        existing = path.read_text(encoding="utf-8") if path.is_file() else None
        if existing != content:
            print(f"out of date: {path}", file=sys.stderr)
            return False
        return True

    if path.is_file() and path.read_text(encoding="utf-8") == content:
        return True

    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")
    return True


def _module_name(namespace: str) -> str:
    return re.sub(r"[^0-9A-Za-z]+", "_", namespace).strip("_").lower()


def _generate_all(args: argparse.Namespace) -> int:
    if args.input or args.cpp_out or args.py_package_dir:
        _fail("--config-dir cannot be combined with --input/--cpp-out/--py-package-dir")
    if not args.cpp_out_root and not args.py_out_root:
        _fail("--config-dir requires --cpp-out-root and/or --py-out-root")

    inputs = sorted(args.config_dir.glob("*.yaml"))
    if not inputs:
        _fail(f"no *.yaml files found in '{args.config_dir}'")

    ok = True
    headers: List[Path] = []
    packages: List[Tuple[str, Path]] = []
    seen: Dict[str, Path] = {}
    definitions: List[Tuple[Path, Definition]] = []

    parent = args.parent_namespace or ""
    if parent and not NAMESPACE_PATTERN.match(parent):
        _fail(f"invalid parent namespace {parent!r}")
    parent_module = _module_name(parent)

    # 先读取并校验全部文件，再写出；任一文件校验失败时不写出任何生成物
    loaded: List[_Loaded] = []
    for path in inputs:
        if path.stem in RESERVED_STEMS:
            _fail_rule(
                path, path.stem, "V8",
                "file name is reserved for the aggregated enums.hpp / enums.py",
            )
        definition = load_definition(path)
        definitions.append((path, definition))
        child = definition.namespace
        child_module = _module_name(child or path.stem)
        module_key = f"{parent_module}/{child_module}" if parent_module else child_module
        if module_key in seen:
            _fail(
                f"'{path}' and '{seen[module_key]}' both map to python module "
                f"'{module_key}'; give each YAML a distinct 'namespace'"
            )
        seen[module_key] = path

        full_namespace = f"{parent}::{child}" if parent and child else (parent or child)
        if not full_namespace:
            _fail(
                f"'{path}' declares no 'namespace' and no --parent-namespace was given"
            )
        definition = replace(definition, namespace=full_namespace)
        loaded.append(_Loaded(path=path, definition=definition, child_module=child_module))

    resolved = _resolve_references(loaded, parent_module or None)
    # 被引用段名 → 被引用段，供聚合头文件与聚合模块使用
    ref_targets: Dict[str, RefTarget] = {
        target.section: target for targets in resolved.values() for target in targets.values()
    }
    merged = _merge_sections(definitions) if parent_module else []

    for item in loaded:
        path, definition, child_module = item.path, item.definition, item.child_module
        refs = {
            section.spec.name: resolved[(path, section.spec.name)]
            for section in definition.sections
            if section.spec.attributes
        }

        if args.cpp_out_root:
            header_dir = args.cpp_out_root / (parent_module if parent_module else child_module)
            header = header_dir / f"{path.stem}.hpp"
            ok = _emit(header, render_cpp(definition, path.name, refs), args.check) and ok
            headers.append(header)

        if args.py_out_root:
            pkg_dir = args.py_out_root / parent_module / child_module if parent_module \
                else args.py_out_root / child_module
            pkg_name = f"{parent_module}.{child_module}" if parent_module else child_module
            ok = _emit(
                pkg_dir / f"{path.stem}.py",
                render_python(definition, path.name, refs),
                args.check,
            ) and ok
            ok = _emit(
                pkg_dir / "__init__.py",
                render_python_init(definition, pkg_name, path.stem, path.name),
                args.check,
            ) and ok
            packages.append((pkg_name, pkg_dir))

    if parent_module:
        sources = ", ".join(path.name for path, _ in definitions)
        if args.cpp_out_root:
            aggregate = args.cpp_out_root / parent_module / "enums.hpp"
            ok = _emit(
                aggregate,
                render_cpp_aggregate(merged, parent, sources, parent_module, ref_targets),
                args.check,
            ) and ok
            headers.append(aggregate)
        if args.py_out_root:
            ok = _emit(
                args.py_out_root / parent_module / "enums.py",
                render_python_aggregate(merged, sources, ref_targets),
                args.check,
            ) and ok

    if args.cmake_manifest:
        lines = [
            "# Generated by zotorq_enum_generate. Do not edit.",
            "",
            "set(zotorq_enum_generated_headers",
        ]
        lines.extend(f'  "{header.as_posix()}"' for header in headers)
        lines.extend([")", "", "set(zotorq_enum_generated_python_packages"])
        lines.extend(f'  "{name}|{path.as_posix()}"' for name, path in packages)
        lines.extend([")", ""])
        py_dir = args.py_out_root.as_posix() if args.py_out_root else ""
        lines.append(f'set(zotorq_enum_generated_python_dir "{py_dir}")')
        lines.append("")
        ok = _emit(args.cmake_manifest, "\n".join(lines), args.check) and ok

    if not ok:
        return 1

    if not args.quiet:
        for header in headers:
            print(f"generated: {header}")
        for name, path in packages:
            print(f"generated: {path} (python package {name})")
    return 0


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate C++ and Python enums for API ids and error codes from YAML."
    )
    parser.add_argument("--input", type=Path, help="YAML definition file")
    parser.add_argument(
        "--config-dir",
        type=Path,
        help="directory of YAML files, generates one module per file",
    )
    parser.add_argument("--cpp-out", type=Path, help="path of the generated C++ header")
    parser.add_argument(
        "--cpp-out-root",
        type=Path,
        help="root directory for C++ headers (used with --config-dir)",
    )
    parser.add_argument(
        "--py-package-dir",
        type=Path,
        help="directory of the generated Python package (gets api_codes.py and __init__.py)",
    )
    parser.add_argument(
        "--py-out-root",
        type=Path,
        help="root directory for Python packages (used with --config-dir)",
    )
    parser.add_argument(
        "--cmake-manifest",
        type=Path,
        help="path of the CMake manifest listing all generated outputs",
    )
    parser.add_argument(
        "--namespace",
        help="C++ namespace to use, overrides the 'namespace' key in the YAML file",
    )
    parser.add_argument(
        "--parent-namespace",
        help="outer C++ namespace prepended to the YAML 'namespace' (e.g. the ROS package name)",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="do not write files, fail if the existing files are out of date",
    )
    parser.add_argument("--quiet", action="store_true", help="suppress the summary output")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)

    if args.config_dir:
        return _generate_all(args)

    if not args.input:
        _fail("either --input or --config-dir is required")
    if args.cpp_out_root or args.py_out_root or args.cmake_manifest:
        _fail("--cpp-out-root/--py-out-root/--cmake-manifest require --config-dir")

    if not args.cpp_out and not args.py_package_dir:
        _fail("at least one of --cpp-out or --py-package-dir is required")

    definition = load_definition(args.input)
    if args.namespace:
        if not NAMESPACE_PATTERN.match(args.namespace):
            _fail(f"invalid C++ namespace {args.namespace!r}")
        definition = replace(definition, namespace=args.namespace)
    if args.parent_namespace:
        if not NAMESPACE_PATTERN.match(args.parent_namespace):
            _fail(f"invalid parent namespace {args.parent_namespace!r}")
        definition = replace(
            definition,
            namespace=(
                f"{args.parent_namespace}::{definition.namespace}"
                if definition.namespace
                else args.parent_namespace
            ),
        )

    # 单文件模式下被引用段须在同一文件中（V4）
    resolved = _resolve_references(
        [_Loaded(path=args.input, definition=definition, child_module="")], None
    )
    refs = {
        section.spec.name: resolved[(args.input, section.spec.name)]
        for section in definition.sections
        if section.spec.attributes
    }

    source_name = args.input.name
    ok = True
    written: List[Path] = []

    if args.cpp_out:
        cpp_content = render_cpp(definition, source_name, refs)
        ok = _emit(args.cpp_out, cpp_content, args.check) and ok
        written.append(args.cpp_out)

    if args.py_package_dir:
        py_content = render_python(definition, source_name, refs)
        module_path = args.py_package_dir / f"{args.input.stem}.py"
        init_path = args.py_package_dir / "__init__.py"
        init_content = render_python_init(
            definition, args.py_package_dir.name, args.input.stem, source_name
        )
        ok = _emit(module_path, py_content, args.check) and ok
        ok = _emit(init_path, init_content, args.check) and ok
        written.extend([module_path, init_path])

    if not ok:
        return 1

    if not args.quiet:
        for path in written:
            print(f"generated: {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
