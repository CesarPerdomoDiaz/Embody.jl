# Compile a typical run when the package is installed, so that the first press of
# Run in the editor does not have to wait for it.
using PrecompileTools: @compile_workload

@compile_workload begin
    for name in example_names()
        doc = JSON.parse(JSON.json(to_json(read_document(joinpath(EXAMPLE_FILES, "$name.toml")))); dicttype = Dict{String,Any})
        body = Dict{String,Any}("document" => doc)
        JSON.json(check_document(get_document(body)))
        session = EditorSession("", nothing, nothing, nothing, nothing, false, 0.0, Base.Event())
        JSON.json(run_document(session, get_document(body)))
        parse_document(format_document(doc))
    end
    JSON.json(library_description())
    # The first use of each block, so that placing one in the editor is quick.
    every = Dict{String,Any}("name" => "all", "connections" => Any[], "blocks" =>
        Any[Dict{String,Any}("name" => lowercase(t.name), "type" => t.name) for t in LIBRARY if t.name != "Subsystem"])
    for reset in ("none", "rising")
        foreach(b -> endswith(b["type"], "Integrator") && (b["reset"] = reset), every["blocks"])
        JSON.json(check_document(every))
    end
end
