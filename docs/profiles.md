# One entry point for related profiles

HARD CLI 0.3.0 can select one complete definition before validation.
A file with no profile declarations keeps its original behavior.

```hard
hard 0.0.1

profile default {
    device bench {
        observe stdin
        ...["parts/joints.inc"]
    }
}

profile playback {
    device replay {
        observe stdin
        ...["parts/joints.inc"]
    }
}
```

The [shared declarations](../examples/profiles/parts/joints.inc) are ordinary
HARD lines. Commands such as check and inspect select default. Other profiles
are never combined with it. Expand a named variant explicitly and review
the resulting definition before running it.

```sh
hard check examples/profiles/robot.hard
hard expand examples/profiles/robot.hard --profile playback
```

For templates with model directives, build with the urdf feature and use
`hard compile FILE --profile NAME --urdf MODEL`. URDF selection and joint
checks run after expansion. The Rust library's pure parse function accepts
the resulting standalone document and does no file I/O.

## Sharing declarations inside one file

Use a top-level definition for repeated configuration. It may appear before
or after the profiles that use it. Expansion preserves declaration order at
the insertion site. Inline references never read a file.

```hard
hard 0.0.1

define arm {
    joint elbow
    joint wrist
}

profile default {
    device bench {
        observe stdin
        ...arm
    }
}
```

## Resolution rules

- Declare exactly one default profile and give each additional profile a unique name.
- Use a single spread per line with `...NAME` or the literal path `parts/NAME.inc` beside the
  entry file. Names contain 1–64 ASCII letters, digits or underscores.
- Each selected profile can reference up to 32 distinct parts once each. Inline and external parts share this limit and cannot use the same name in a profile.
  The entry, individual parts and expanded document each have a 64 KiB limit.
- Parts may contain complete nested blocks. They cannot close the enclosing
  block, include another file or declare a profile. Symbolic links at the parts
  directory or leaf are rejected. Use a trusted, immutable checkout.
- No shell substitution, remote fetch or automatic motion permission occurs.
  Review selected profiles separately. Checking default does not check siblings.
