FeatureScript 3149;
import(path : "onshape/std/common.fs", version : "3149.0");

// Adds one mate connector to an imported part, at a frame that the CAD source
// exports to <part>-connectors.json. When that file is updated in Onshape, the
// connector moves with it, and the mates that use it stay attached.

annotation { "Feature Type Name" : "Part connector",
        "Feature Name Template" : "#connector",
        "Feature Type Description" : "Mate connector from the connectors file of a part" }
export const partConnector = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Connectors file" }
        definition.file is JSONData;

        annotation { "Name" : "Connector" }
        definition.connector is string;
    }
    {
        const connectors = definition.file.jsonData;
        if (connectors == undefined)
            throw regenError("Select the connectors file of the part.", ["file"]);

        const frame = connectors[definition.connector];
        if (frame == undefined)
            throw regenError("The file has no connector '" ~ definition.connector ~ "'. It has: " ~
                    join(keys(connectors), ", "), ["connector"]);

        const parts = qAllModifiableSolidBodies();
        if (size(evaluateQuery(context, parts)) != 1)
            throw regenError("The Part Studio must hold one part, imported above this feature.");

        opMateConnector(context, id, {
                    "coordSystem" : coordSystem(
                        vector(frame.origin) * millimeter, vector(frame.x_axis), vector(frame.z_axis)),
                    "owner" : parts });
    });
