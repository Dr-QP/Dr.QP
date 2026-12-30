# Onshape for assemblies

Dr.QP's parts are Python code in [`cad/`](https://github.com/Dr-QP/Dr.QP/tree/main/cad).
[Onshape](https://cad.onshape.com) only assembles them. This page sets up the account, the API key,
and the agent tools. The rules for connectors, and the steps to add and update a part, are in
[`cad/AGENTS.md`](https://github.com/Dr-QP/Dr.QP/blob/main/cad/AGENTS.md).

## How the pieces fit

| Piece                     | Role                                                                      |
| ------------------------- | ------------------------------------------------------------------------- |
| `cad/*.py`                | Source of every part. Exports a STEP file and a connectors file           |
| `part_connector.fs`       | Onshape feature that turns the connectors file into mate connectors       |
| Onshape in the browser    | Imports, assemblies, and mates. Does not use up API calls                 |
| Onshape REST API          | The same from a script: documents, uploads, features, mates, measurements |
| Onshape FeatureScript MCP | Lets an agent write and test FeatureScript, and search its documentation  |

For someone who knows Fusion:

| Onshape        | Closest in Fusion                                                   |
| -------------- | ------------------------------------------------------------------- |
| Document       | A project folder with its designs, as tabs with a shared history    |
| Part Studio    | The modeling workspace. One can hold several parts                  |
| Assembly       | Components and joints, which Onshape calls mates                    |
| Feature Studio | No match. Holds the code of a custom feature                        |
| Version        | A named snapshot. Other documents use a version, not the live state |

## Documents

- [Project folder](https://cad.onshape.com/documents?nodeId=10ef055f0501aecf45da52ed&resourceType=folder)
- [Dr.QP Robot](https://cad.onshape.com/documents/c09a72e61fcd69955eb932a7), in the project folder

`Dr.QP Robot` holds everything: the imported parts, the **Part connector** feature, and the assembly.
Each part has its own Part Studio tab, next to the tabs of its STEP file and connectors file. A part
used several times is imported once and inserted as often as needed.

The assembly **Robot** has the body, the six legs, and the electronics with the batteries, joined
through their connectors. Its bottom plate is fixed, and the three joints of each leg turn.
`place_body()`, `place_leg()`, and `place_electronics()` in
[`cad/robot.py`](https://github.com/Dr-QP/Dr.QP/blob/main/cad/robot.py) join the same connectors, so
they show which ones belong together. The boards are simple shapes from
[`cad/electronics.py`](https://github.com/Dr-QP/Dr.QP/blob/main/cad/electronics.py), which also lists
where their dimensions come from.

One document keeps updates simple. A new export of a part reaches the assembly at once, while a part
in another document needs a new version there and an updated reference. Git keeps the history of the
parts.

The account is on the Free plan, which only allows public documents. Do not upload files whose
license does not clearly allow sharing them, such as the manufacturer's STEP model of the servo.

## API key

1. In Onshape, open the account menu, then **My account**, **Developer**, **API keys**, and
   **Create new API key**.
2. Allow reading and writing documents only. Leave deleting, sharing, and purchases off. Tabs and
   documents are then deleted in the browser only.
3. Turn on **Enable TTL** and pick an expiry date.
4. Copy both keys into a 1Password item of the type _API Credential_: the access key into
   `username`, the secret key into `credential`. Onshape shows the secret key only once.

The key acts as the user who made it, on every document that user can edit. Never commit it, paste it
into a chat, or write it to a file.

## Command line access

The key is read with the 1Password CLI, `op`. It signs in with a service account token in
`OP_SERVICE_ACCOUNT_TOKEN`, which needs read access to the vault of the item. Install `op` without
adding it to the project's tools:

```bash
mise install aqua:1password/cli@2.44.0
```

Define a function that reads the key for each call. `ONSHAPE_KEY` is the
[secret reference](https://developer.1password.com/docs/cli/secret-references/) of the item, without
a field:

```bash
export ONSHAPE_KEY='op://<vault>/<item>'

onshape() {
  local method=$1 path=$2 access secret
  shift 2
  access=$(mise exec aqua:1password/cli@2.44.0 -- op read "$ONSHAPE_KEY/username") || return
  secret=$(mise exec aqua:1password/cli@2.44.0 -- op read "$ONSHAPE_KEY/credential") || return
  curl -sS --fail-with-body -X "$method" -H 'Accept: application/json' "$@" \
    -K <(printf 'user = "%s:%s"\n' "$access" "$secret") \
    "https://cad.onshape.com/api/v10$path"
}
```

The key goes to `curl` through a pipe, so it does not show in the process list. Check the setup by
listing the tabs of the robot document. Take the IDs from the address of a document, which has the
form `/documents/<did>/w/<wid>/e/<eid>`:

```bash
onshape GET /documents/d/c09a72e61fcd69955eb932a7/w/d7a9a1e793e8b3efed46a2e6/elements | jq -r '.[].name'
```

## Useful API calls

| Task                          | Call                                                                         |
| ----------------------------- | ---------------------------------------------------------------------------- |
| Create a document in a folder | `POST /documents` with `name`, `parentId` (the folder), and `isPublic: true` |
| Import a file as a new tab    | `POST /blobelements/d/{did}/w/{wid}`                                         |
| Update a file in its tab      | `POST /blobelements/d/{did}/w/{wid}/e/{eid}`                                 |
| Write a Feature Studio        | `POST /featurestudios/d/{did}/w/{wid}/e/{eid}`                               |
| Add a feature or connector    | `POST /partstudios/d/{did}/w/{wid}/e/{eid}/features`                         |
| Measure a part                | `POST /partstudios/d/{did}/w/{wid}/e/{eid}/featurescript`                    |
| Insert a part in an assembly  | `POST /assemblies/d/{did}/w/{wid}/e/{eid}/instances`                         |
| Insert many parts, placed     | `POST /assemblies/d/{did}/w/{wid}/e/{eid}/transformedinstances`              |
| Add a mate                    | `POST /assemblies/d/{did}/w/{wid}/e/{eid}/features`                          |
| Read positions and connectors | `GET /assemblies/d/{did}/w/{wid}/e/{eid}?includeMateConnectors=true`         |

- File uploads are multipart forms with the fields `file` and `encodedFilename`. Add
  `translate=true` for a STEP file and `translate=false` for a connectors file.
- A custom feature needs the `namespace` that
  `GET /featurestudios/d/{did}/w/{wid}/e/{eid}/featurespecs` returns.
- A mate refers to a connector of a part with a `BTMPartStudioMateConnectorQuery-1324`: the ID of the
  instance in `path`, and the ID of the connector feature in `featureId`.
- Set `primaryAxisAlignment` of a mate to `true`, so the two connectors face each other. In the answer
  of the assembly, `matedCS` of the second connector then has its Z axis already turned around.
- To check an assembly, insert the parts at the places of `cad/robot.py`, add the mates, and compare
  the transforms. A wrong mate moves a part away.

The [API Explorer](https://cad.onshape.com/glassworks/explorer/) describes every call.

## MCP server for agents

Onshape's FeatureScript server signs in through the browser, not with the API key. Add it to Claude
Code, then run `/mcp` in a session to sign in:

```bash
claude mcp add --transport http onshape https://fs-mcp.labs.onshape.app/mcp
```

It can create and write Feature Studios, test a feature before it is stored, and report how many API
calls are left. It cannot create documents, add a feature to a Part Studio of your choice, or build
assemblies. Use the REST API or the browser for those.

## API limit

The Free plan allows 2,500 API calls a year. The REST API and the MCP server share them. Work in the
browser and failed REST calls do not count. When they run out, calls are refused until the next
yearly cycle, and the browser keeps working.

- Check shapes and fit with the tests in `cad/`, before anything is uploaded.
- Read all measurements of a part with one script instead of one call each.
- Do not poll Onshape from a script or from CI.
