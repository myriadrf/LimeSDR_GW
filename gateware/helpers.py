# Helper utilities for gateware-related tasks.
#
# This module exports a Migen/LiteX module hierarchy as a JSON tree, including the source location
# where every module and CSR is defined and instantiated.
#
# Importing this module installs small hooks that record instantiation call-sites. Import it before
# building the SoC, otherwise the inst_file/inst_line fields are left empty.

import functools
import inspect
import json
import os
import sys

import migen.fhdl.module as migen_module

from litex.gen.fhdl.module import LiteXModule
from litex.soc.interconnect import csr as litex_csr

# Call-Site Recording ------------------------------------------------------------------------------

# Frames from these files only forward the assignment/instantiation, the interesting one is above.
_FORWARDING_FILES = {os.path.realpath(func.__code__.co_filename) for func in (
    lambda: None,                       # This file.
    migen_module.Module.finalize,       # Migen's Module.
    LiteXModule.__setattr__,            # LiteX's LiteXModule.
    litex_csr._CSRBase.__init__,        # LiteX's CSRs.
)}

_realpath = functools.lru_cache(maxsize=None)(os.path.realpath)

def _get_call_site():
    """Return the (file, line) of the closest caller that is not only forwarding the call."""
    frame = sys._getframe(1)
    while frame is not None:
        if _realpath(frame.f_code.co_filename) not in _FORWARDING_FILES:
            return frame.f_code.co_filename, frame.f_lineno
        frame = frame.f_back
    return None, None

def _record_submodules(parent, value):
    # A module can be registered in several parents, so call-sites are stored per parent.
    site = _get_call_site()
    for child in migen_module._flat_list(value):
        vars(child).setdefault("_inst_sites", {}).setdefault(id(parent), site)

def _install_call_site_hooks():
    submodules_cls = migen_module._ModuleSubmodules
    if getattr(submodules_cls, "_records_call_sites", False):
        return

    submodules_setattr = submodules_cls.__setattr__
    submodules_iadd    = submodules_cls.__iadd__
    csr_init           = litex_csr._CSRBase.__init__
    collect_submodules = migen_module.Module._collect_submodules

    def __setattr__(self, name, value):
        _record_submodules(self._fm, value)
        submodules_setattr(self, name, value)

    def __iadd__(self, other):
        _record_submodules(self._fm, other)
        return submodules_iadd(self, other)

    # Note: The first argument has to be named self, Migen's tracer relies on it to find CSR names.
    @functools.wraps(csr_init)
    def __init__(self, *args, **kwargs):
        csr_init(self, *args, **kwargs)
        # LiteX prefixes the name with the module names when collecting CSRs, keep the original one.
        vars(self)["_inst_name"] = self.name
        vars(self)["_inst_site"] = _get_call_site()

    # Migen merges the logic of the submodules in their parent when finalizing. This is last called
    # just before merging: Keep what belongs to the module itself, needed to export the netlist.
    def _collect_submodules(self):
        subfragments = collect_submodules(self)
        fragment     = self._fragment
        vars(self)["_own_logic"] = (
            list(fragment.comb),
            [statement for statements in fragment.sync.values() for statement in statements],
            list(fragment.specials),
        )
        return subfragments

    submodules_cls.__setattr__         = __setattr__
    submodules_cls.__iadd__            = __iadd__
    submodules_cls._records_call_sites = True
    litex_csr._CSRBase.__init__        = __init__
    migen_module.Module._collect_submodules = _collect_submodules

_install_call_site_hooks()

# Hierarchy Export ---------------------------------------------------------------------------------

def _is_csr(obj):
    return isinstance(obj, litex_csr._CSRBase)

def _is_module(obj):
    return isinstance(obj, migen_module.Module) and not _is_csr(obj)

@functools.lru_cache(maxsize=None)
def _get_definition(cls):
    """Return the (file, line) of a class definition, (None, None) when not available."""
    try:
        return inspect.getsourcefile(cls), inspect.getsourcelines(cls)[1]
    except (OSError, TypeError):
        return None, None

def _iter_attributes(mod):
    """Yield (name, value) for the attributes of mod, including the items of list/tuple/dict."""
    for attr, value in list(vars(mod).items()):
        yield attr, value
        if isinstance(value, (list, tuple)):
            for i, item in enumerate(value):
                yield f"{attr}[{i}]", item
        elif isinstance(value, dict):
            for key, item in value.items():
                yield f"{attr}[{key}]", item

def _get_submodules(mod):
    """Return the (name, submodule) list of mod, with a unique name for each submodule.

    Submodules added with "self.submodules += ..." have no name in Migen. They are named after the
    attribute that references them when there is one, after their class otherwise.
    """
    attr_names = {}
    for name, value in _iter_attributes(mod):
        if _is_module(value) and not name.startswith("_"):
            attr_names.setdefault(id(value), name)

    submodules = []
    seen       = set()
    used       = set()
    for name, submodule in mod._submodules:
        if not _is_module(submodule) or id(submodule) in seen:
            continue
        seen.add(id(submodule))
        base  = attr_names.get(id(submodule)) or name or submodule.__class__.__name__
        name  = base
        index = 1
        while name in used:
            name   = f"{base}_{index}"
            index += 1
        used.add(name)
        submodules.append((name, submodule))
    return submodules

def _make_node(name, obj, path, inst_site, children=()):
    def_file,  def_line  = _get_definition(obj.__class__)
    inst_file, inst_line = inst_site
    return {
        "name"      : name,
        "type"      : obj.__class__.__name__,
        "path"      : path,
        "def_file"  : def_file,
        "def_line"  : def_line,
        "inst_file" : inst_file,
        "inst_line" : inst_line,
        "children"  : list(children),
    }

def module_to_tree(mod, name=None):
    """Return a dict representing the hierarchy of a Migen Module/LiteXModule.

    Each module is expanded once, below the parent that owns it in the generated design. Attributes
    referencing a module owned by another parent are exported as leaf nodes, with the path of the
    actual module in "ref" and "cycle" set.

    CSRs are exported below the module declaring them, with the name LiteX uses for the register map.
    """
    root_name = name or mod.__class__.__name__

    # First pass: Find the owner of each module, following Migen's collection order.
    paths    = {id(mod): root_name}
    children = {}
    def collect(parent):
        owned = children[id(parent)] = []
        for child_name, child in _get_submodules(parent):
            if id(child) not in paths:
                paths[id(child)] = f"{paths[id(parent)]}.{child_name}"
                owned.append((child_name, child))
                collect(child)
    collect(mod)

    # Second pass: Build the tree.
    seen_csrs = set()
    def build(node_name, node, inst_site):
        path  = paths[id(node)]
        nodes = []
        # CSRs.
        for attr, value in list(vars(node).items()):
            if _is_csr(value) and id(value) not in seen_csrs:
                seen_csrs.add(id(value))
                csr_name = vars(value).get("_inst_name", attr.lstrip("_"))
                csr_site = vars(value).get("_inst_site", (None, None))
                nodes.append(_make_node(csr_name, value, f"{path}.{csr_name}", csr_site))
        # Submodules.
        owned = children[id(node)]
        for child_name, child in owned:
            site = vars(child).get("_inst_sites", {}).get(id(node), (None, None))
            nodes.append(build(child_name, child, site))
        # References to modules owned by another parent.
        listed = {id(child) for _, child in owned}
        for attr, value in _iter_attributes(node):
            if attr.startswith("_") or not _is_module(value):
                continue
            if id(value) in listed or id(value) not in paths:
                continue
            listed.add(id(value))
            site = vars(value).get("_inst_sites", {}).get(id(node), (None, None))
            ref  = _make_node(attr, value, f"{path}.{attr}", site)
            ref["ref"]   = paths[id(value)]
            ref["cycle"] = True
            nodes.append(ref)
        return _make_node(node_name, node, path, inst_site, nodes)
    return build(root_name, mod, (None, None))

def write_json(data, outfile, indent=None):
    """Write a JSON file in one step, tools watching it never see it partially written."""
    tmpfile = f"{outfile}.tmp"
    with open(tmpfile, "w") as f:
        json.dump(data, f, indent=indent)
        f.write("\n")
    os.replace(tmpfile, outfile)

def write_module_hierarchy_json(mod, outfile="soc_structure.json", name="SoC"):
    """Write the hierarchy of mod to a JSON file."""
    write_json(module_to_tree(mod, name=name), outfile, indent=2)
