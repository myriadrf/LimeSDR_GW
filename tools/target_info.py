#!/usr/bin/env python3
"""Print the command-line options of a LiteX target script as JSON.

The target's own main() runs up to its parse_args() call, where the real argparse parser is
captured and described. Nothing is built.

stdout carries only the JSON document. Anything the target or its imports print goes to stderr.
"""

import argparse
import importlib.util
import json
import os
import sys
import traceback

REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# argparse's own group titles, which say nothing about the option.
DEFAULT_GROUPS = ("options", "optional arguments", "positional arguments")


class ParserCaptured(BaseException):
    """Raised in place of argument parsing. Not an Exception, so targets do not swallow it."""

    def __init__(self, parser):
        super().__init__()
        self.parser = parser


def capture_parser(self, args=None, namespace=None):
    raise ParserCaptured(self)


def describe_action(action, group, exclusive_group):
    if isinstance(action, argparse.BooleanOptionalAction):
        kind = "toggle"  # Has both --name and --no-name.
    elif action.nargs == 0:
        kind = "flag"    # Takes no value: either given or not.
    elif action.type is int:
        kind = "int"
    elif action.type is float:
        kind = "float"
    else:
        kind = "string"
    return {
        "dest"            : action.dest,
        "flags"           : list(action.option_strings),
        "help"            : None if action.help == argparse.SUPPRESS else action.help,
        "default"         : None if action.default == argparse.SUPPRESS else action.default,
        "choices"         : None if action.choices is None else list(action.choices),
        "type"            : kind,
        "nargs"           : action.nargs,
        "group"           : group,
        "exclusive_group" : exclusive_group,
    }


def describe_parser(parser):
    groups = {}
    for group in parser._action_groups:
        title = (group.title or "").rstrip(":")
        if title and title.lower() not in DEFAULT_GROUPS:
            groups.update({id(action): title for action in group._group_actions})
    exclusive = {}
    for index, group in enumerate(parser._mutually_exclusive_groups):
        exclusive.update({id(action): index for action in group._group_actions})
    return [
        describe_action(action, groups.get(id(action)), exclusive.get(id(action)))
        for action in parser._actions
        if action.option_strings and not isinstance(action, argparse._HelpAction)
    ]


def extract_options(target_path):
    sys.path.insert(0, REPO_DIR)
    sys.argv = [target_path]

    spec   = importlib.util.spec_from_file_location("target_module", target_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if not hasattr(module, "main"):
        raise RuntimeError(f"No main() function found in {target_path}")

    argparse.ArgumentParser.parse_args       = capture_parser
    argparse.ArgumentParser.parse_known_args = capture_parser
    try:
        module.main()
    except ParserCaptured as captured:
        return describe_parser(captured.parser)
    raise RuntimeError(f"main() in {target_path} did not parse any arguments")


def main():
    if len(sys.argv) != 2:
        print("Usage: target_info.py <target_script_path>", file=sys.stderr)
        return 2

    # Keep the real stdout for the JSON and point fd 1 at stderr, for child processes too.
    json_out = os.fdopen(os.dup(1), "w")
    sys.stdout.flush()
    os.dup2(2, 1)

    try:
        options = extract_options(sys.argv[1])
    except (Exception, SystemExit):
        traceback.print_exc()
        return 1

    with json_out:
        json.dump(options, json_out, indent=2, default=str)
        json_out.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
