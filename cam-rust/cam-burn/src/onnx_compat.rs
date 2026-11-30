// ONNX graph fixes required by `onnx-ir` / `burn-onnx` type inference.

use std::collections::HashSet;

use cam_isp::onnx::proto::Proto;

#[derive(Debug, Clone)]
pub struct Field {
    pub number: u32,
    pub wire: u32,
    pub payload: Vec<u8>,
}

fn read_varint(bytes: &[u8], offset: &mut usize) -> Result<u64, String> {
    let mut value = 0;
    let mut shift = 0;
    loop {
        let byte = *bytes
            .get(*offset)
            .ok_or("truncated varint")
            .map_err(|e| e.to_string())?;
        *offset += 1;
        value |= u64::from(byte & 0x7f) << shift;
        if byte & 0x80 == 0 {
            return Ok(value);
        }
        shift += 7;
        if shift >= 64 {
            return Err("varint overflow".to_string());
        }
    }
}

fn write_varint(mut value: u64, out: &mut Vec<u8>) {
    while value >= 0x80 {
        out.push((value as u8) | 0x80);
        value >>= 7;
    }
    out.push(value as u8);
}

pub fn parse_fields(bytes: &[u8]) -> Result<Vec<Field>, String> {
    let mut fields = Vec::new();
    let mut offset = 0;
    while offset < bytes.len() {
        let tag = read_varint(bytes, &mut offset)?;
        let number = (tag >> 3) as u32;
        let wire = (tag & 7) as u32;
        let payload_len = match wire {
            0 => {
                let mut end = offset;
                read_varint(bytes, &mut end)?;
                end - offset
            }
            1 => 8,
            2 => read_varint(bytes, &mut offset)? as usize,
            3 => {
                let start = offset;
                let mut depth = 1usize;
                loop {
                    let tag_start = offset;
                    let nested = read_varint(bytes, &mut offset)?;
                    let nested_number = (nested >> 3) as u32;
                    let nested_wire = (nested & 7) as u32;
                    if nested_wire == 4 {
                        if nested_number != number {
                            return Err("mismatched protobuf group end".into());
                        }
                        depth -= 1;
                        if depth == 0 {
                            break tag_start - start;
                        }
                        continue;
                    }
                    match nested_wire {
                        0 => {
                            read_varint(bytes, &mut offset)?;
                        }
                        1 => offset += 8,
                        2 => offset += read_varint(bytes, &mut offset)? as usize,
                        3 => depth += 1,
                        5 => offset += 4,
                        _ => return Err(format!("unsupported protobuf wire type {nested_wire}")),
                    }
                    if offset > bytes.len() {
                        return Err("truncated protobuf group".into());
                    }
                }
            }
            5 => 4,
            _ => return Err(format!("unsupported protobuf wire type {wire}")),
        };
        let end = offset
            .checked_add(payload_len)
            .ok_or("protobuf length overflow")?;
        let payload = bytes
            .get(offset..end)
            .ok_or("truncated protobuf field")?
            .to_vec();
        offset = end;
        fields.push(Field {
            number,
            wire,
            payload,
        });
    }
    Ok(fields)
}

pub fn write_fields(fields: &[Field]) -> Vec<u8> {
    let mut out = Vec::new();
    for field in fields {
        write_varint(((field.number << 3) | field.wire) as u64, &mut out);
        if field.wire == 2 {
            write_varint(field.payload.len() as u64, &mut out);
        }
        out.extend_from_slice(&field.payload);
        if field.wire == 3 {
            write_varint(((field.number << 3) | 4) as u64, &mut out);
        }
    }
    out
}

fn field_string(message: &[u8], number: u32) -> Option<String> {
    parse_fields(message)
        .ok()?
        .into_iter()
        .find(|f| f.number == number && f.wire == 2)
        .map(|f| String::from_utf8_lossy(&f.payload).into_owned())
}

fn as_string(payload: &[u8]) -> String {
    String::from_utf8_lossy(payload).into_owned()
}

fn squeeze_axes(attr: &[u8]) -> Option<Vec<i64>> {
    let mut values = Vec::new();
    for field in parse_fields(attr).ok()? {
        if field.number != 8 {
            continue;
        }
        if field.wire == 0 {
            let mut offset = 0;
            values.push(read_varint(&field.payload, &mut offset).ok()? as i64);
        } else if field.wire == 2 {
            let mut offset = 0;
            while offset < field.payload.len() {
                values.push(read_varint(&field.payload, &mut offset).ok()? as i64);
            }
        }
    }
    (!values.is_empty()).then_some(values)
}

fn lift_node_squeeze(node: &[u8], constants: &mut Vec<Vec<u8>>) -> Result<Vec<u8>, String> {
    let fields = parse_fields(node)?;
    let is_squeeze = fields
        .iter()
        .any(|f| f.number == 4 && f.wire == 2 && as_string(&f.payload) == "Squeeze");
    if !is_squeeze {
        return Ok(node.to_vec());
    }

    let mut axes = None;
    let mut kept = Vec::new();
    for field in fields {
        if field.number == 5 {
            if let Some(name) = field_string(&field.payload, 1) {
                if name == "axes" {
                    axes = squeeze_axes(&field.payload);
                    continue;
                }
            }
        }
        kept.push(field);
    }
    let Some(axes) = axes else {
        return Ok(node.to_vec());
    };

    let output = kept
        .iter()
        .find(|f| f.number == 2 && f.wire == 2)
        .map(|f| String::from_utf8_lossy(&f.payload).into_owned())
        .ok_or("Squeeze node has no output")?;
    let axes_name = format!("{output}_squeeze_axes");
    kept.push(Field {
        number: 1,
        wire: 2,
        payload: axes_name.as_bytes().to_vec(),
    });

    let tensor = Proto::tensor_proto_int64(&axes_name, &axes);
    let mut constant = Proto::string(4, "Constant");
    constant.extend_from_slice(&Proto::string(2, &axes_name));
    constant.extend_from_slice(&Proto::raw_bytes(
        5,
        &Proto::attribute_tensor("value", &tensor),
    ));
    constants.push(constant);
    Ok(write_fields(&kept))
}

/// Move `Squeeze.axes` from an attribute into a constant tensor input.
///
/// Burn's ONNX 0.22 type inference requires the opset-13 form of `Squeeze`,
/// while softisp's graph fragments still emit the older attribute form.
pub fn lift_squeeze_axes(model: &[u8]) -> Result<Vec<u8>, String> {
    let mut constants = Vec::new();
    let mut model_fields = parse_fields(model)?;
    for field in &mut model_fields {
        if field.number != 7 || field.wire != 2 {
            continue;
        }
        let graph_fields = parse_fields(&field.payload)?;
        let mut rebuilt = Vec::with_capacity(graph_fields.len());
        for graph_field in graph_fields {
            if graph_field.number == 1 && graph_field.wire == 2 {
                let patched = lift_node_squeeze(&graph_field.payload, &mut constants)?;
                for constant in constants.drain(..) {
                    rebuilt.push(Field {
                        number: 1,
                        wire: 2,
                        payload: constant,
                    });
                }
                rebuilt.push(Field {
                    number: 1,
                    wire: 2,
                    payload: patched,
                });
            } else {
                rebuilt.push(graph_field);
            }
        }
        field.payload = write_fields(&rebuilt);
    }
    Ok(write_fields(&model_fields))
}

fn concat_axis(node: &[u8]) -> Option<i64> {
    for field in parse_fields(node).ok()? {
        if field.number != 5 {
            continue;
        }
        if field_string(&field.payload, 1).as_deref() != Some("axis") {
            continue;
        }
        return parse_fields(&field.payload)
            .ok()?
            .into_iter()
            .find(|f| f.number == 3 && f.wire == 0)
            .and_then(|f| {
                let mut offset = 0;
                read_varint(&f.payload, &mut offset).ok()
            })
            .map(|v| v as i64);
    }
    None
}

fn set_concat_axis(node: &[u8], axis: i64) -> Result<Vec<u8>, String> {
    let mut fields = parse_fields(node)?;
    for field in &mut fields {
        if field.number != 5 {
            continue;
        }
        if field_string(&field.payload, 1).as_deref() != Some("axis") {
            continue;
        }
        let mut attr = parse_fields(&field.payload)?;
        for attr_field in &mut attr {
            if attr_field.number == 3 && attr_field.wire == 0 {
                attr_field.payload.clear();
                write_varint(axis as u64, &mut attr_field.payload);
            }
        }
        field.payload = write_fields(&attr);
    }
    Ok(write_fields(&fields))
}

/// Flatten rank-2+ inputs of `Concat` so Burn's type inference accepts the
/// reduction outputs produced by softisp's statistics blocks.
pub fn lift_concat_shapes(model: &[u8]) -> Result<Vec<u8>, String> {
    let mut model_fields = parse_fields(model)?;
    for field in &mut model_fields {
        if field.number != 7 || field.wire != 2 {
            continue;
        }
        let graph_fields = parse_fields(&field.payload)?;
        let mut rebuilt = Vec::with_capacity(graph_fields.len());
        for graph_field in graph_fields {
            if graph_field.number != 1 || graph_field.wire != 2 {
                rebuilt.push(graph_field);
                continue;
            }
            let fields = parse_fields(&graph_field.payload)?;
            let is_concat = fields
                .iter()
                .any(|f| f.number == 4 && f.wire == 2 && as_string(&f.payload) == "Concat");
            let is_stats = fields.iter().any(|f| {
                f.number == 2
                    && f.wire == 2
                    && matches!(
                        as_string(&f.payload).as_str(),
                        "ToneStatsBlock/frame"
                            | "CalibrationBlock/frame"
                            | "CoarseHistogramBlock/frame"
                    )
            });
            if !is_concat || !is_stats {
                rebuilt.push(graph_field);
                continue;
            }

            let mut flattened = false;
            let mut patched = Vec::with_capacity(fields.len());
            for mut node_field in fields {
                if node_field.number == 1 && node_field.wire == 2 {
                    let name = as_string(&node_field.payload);
                    {
                        let flat_name = format!("{name}_concat_flat");
                        let shape_name = format!("{flat_name}_shape");
                        let tensor = Proto::tensor_proto_int64(&shape_name, &[-1]);
                        let mut constant = Proto::string(4, "Constant");
                        constant.extend_from_slice(&Proto::string(2, &shape_name));
                        constant.extend_from_slice(&Proto::raw_bytes(
                            5,
                            &Proto::attribute_tensor("value", &tensor),
                        ));
                        rebuilt.push(Field {
                            number: 1,
                            wire: 2,
                            payload: constant,
                        });
                        let mut reshape = Proto::string(4, "Reshape");
                        reshape.extend_from_slice(&Proto::string(1, &name));
                        reshape.extend_from_slice(&Proto::string(1, &shape_name));
                        reshape.extend_from_slice(&Proto::string(2, &flat_name));
                        rebuilt.push(Field {
                            number: 1,
                            wire: 2,
                            payload: reshape,
                        });
                        let cast_name = format!("{flat_name}_f32");
                        let mut cast = Proto::string(4, "Cast");
                        cast.extend_from_slice(&Proto::string(1, &flat_name));
                        cast.extend_from_slice(&Proto::string(2, &cast_name));
                        cast.extend_from_slice(&Proto::raw_bytes(
                            5,
                            &Proto::attribute_int("to", 1),
                        ));
                        rebuilt.push(Field {
                            number: 1,
                            wire: 2,
                            payload: cast,
                        });
                        node_field.payload = cast_name.as_bytes().to_vec();
                        flattened = true;
                    }
                }
                patched.push(node_field);
            }
            let mut node = write_fields(&patched);
            if flattened && concat_axis(&node).is_some() {
                node = set_concat_axis(&node, 0)?;
            }
            rebuilt.push(Field {
                number: 1,
                wire: 2,
                payload: node,
            });
        }
        field.payload = write_fields(&rebuilt);
    }
    Ok(write_fields(&model_fields))
}

fn node_strings(node: &[u8], number: u32) -> Vec<String> {
    parse_fields(node)
        .unwrap_or_default()
        .into_iter()
        .filter(|field| field.number == number && field.wire == 2)
        .map(|field| as_string(&field.payload))
        .collect()
}

fn node_op(node: &[u8]) -> Option<String> {
    node_strings(node, 4).into_iter().next()
}

fn replace_output(node: &[u8], old: &str, new: &str) -> Vec<u8> {
    let mut fields = parse_fields(node).expect("parsed node");
    let mut replaced = false;
    for field in &mut fields {
        if field.number == 2 && field.wire == 2 && as_string(&field.payload) == old {
            field.payload = new.as_bytes().to_vec();
            replaced = true;
            break;
        }
    }
    debug_assert!(replaced, "node output {old} not found");
    write_fields(&fields)
}

/// Convert comparison results to F32 before arithmetic consumes them.
///
/// ONNX permits boolean tensors as `Mul`/`ReduceSum` inputs, but Burn's
/// numeric tensor ops require a numeric element type. The statistics blocks
/// use comparisons as masks, so a cast to 0.0/1.0 preserves the value exactly.
pub fn cast_bool_comparisons(model: &[u8]) -> Result<Vec<u8>, String> {
    let comparisons = ["Greater", "Less", "GreaterOrEqual", "LessOrEqual", "Equal"];
    let mut model_fields = parse_fields(model)?;
    for field in &mut model_fields {
        if field.number != 7 || field.wire != 2 {
            continue;
        }
        let graph_fields = parse_fields(&field.payload)?;
        let mut rebuilt = Vec::with_capacity(graph_fields.len() * 2);
        for graph_field in graph_fields {
            if graph_field.number != 1 || graph_field.wire != 2 {
                rebuilt.push(graph_field);
                continue;
            }
            let op = node_op(&graph_field.payload);
            let Some(output) = node_strings(&graph_field.payload, 2).into_iter().next() else {
                rebuilt.push(graph_field);
                continue;
            };
            let Some(op) = op else {
                rebuilt.push(graph_field);
                continue;
            };
            if !comparisons.contains(&op.as_str()) {
                rebuilt.push(graph_field);
                continue;
            }

            let bool_output = format!("{output}_bool");
            let patched = replace_output(&graph_field.payload, &output, &bool_output);
            let mut cast = Proto::string(4, "Cast");
            cast.extend_from_slice(&Proto::string(1, &bool_output));
            cast.extend_from_slice(&Proto::string(2, &output));
            cast.extend_from_slice(&Proto::raw_bytes(5, &Proto::attribute_int("to", 1)));
            rebuilt.push(Field {
                number: 1,
                wire: 2,
                payload: patched,
            });
            rebuilt.push(Field {
                number: 1,
                wire: 2,
                payload: cast,
            });
        }
        field.payload = write_fields(&rebuilt);
    }
    Ok(write_fields(&model_fields))
}

fn proto_name(message: &[u8]) -> Option<String> {
    field_string(message, 1)
}

/// Keep only the tensors Burn decodes and order them deterministically.
///
/// `burn-onnx` emits one positional return value per graph output. softisp's
/// composed graphs expose many intermediate taps and repeat tensors as outputs,
/// which makes the generated `forward()` both oversized and non-Copy safe.
/// Selecting the four-to-six tensors the engine actually consumes removes the
/// display branch and leaves a stable contract for the runtime decoder.
pub fn select_graph_outputs(model: &[u8], keep: &[&str]) -> Result<Vec<u8>, String> {
    let mut model_fields = parse_fields(model)?;
    for field in &mut model_fields {
        if field.number != 7 || field.wire != 2 {
            continue;
        }
        let mut graph_fields = parse_fields(&field.payload)?;
        let available: Vec<(String, Field)> = graph_fields
            .iter()
            .filter(|field| field.number == 12 && field.wire == 2)
            .filter_map(|field| proto_name(&field.payload).map(|name| (name, field.clone())))
            .collect();
        for name in keep {
            if !available.iter().any(|(candidate, _)| candidate == name) {
                return Err(format!("ONNX graph has no output `{name}`"));
            }
        }
        let selected: Vec<Field> = keep
            .iter()
            .map(|name| {
                available
                    .iter()
                    .find(|(candidate, _)| candidate == name)
                    .map(|(_, field)| field.clone())
                    .unwrap()
            })
            .collect();
        graph_fields.retain(|field| !(field.number == 12 && field.wire == 2));
        loop {
            let mut used: HashSet<String> = selected
                .iter()
                .filter_map(|field| proto_name(&field.payload))
                .collect();
            for field in &graph_fields {
                if field.number == 1 && field.wire == 2 {
                    for input in node_strings(&field.payload, 1) {
                        used.insert(input);
                    }
                }
            }
            let before = graph_fields.len();
            graph_fields.retain(|field| {
                if field.number != 1 || field.wire != 2 {
                    return true;
                }
                node_strings(&field.payload, 2)
                    .iter()
                    .any(|output| used.contains(output))
            });
            if graph_fields.len() == before {
                break;
            }
        }
        let used_inputs: HashSet<String> = graph_fields
            .iter()
            .filter(|field| field.number == 1 && field.wire == 2)
            .flat_map(|field| node_strings(&field.payload, 1))
            .collect();
        graph_fields.retain(|field| {
            if field.number != 11 || field.wire != 2 {
                return true;
            }
            proto_name(&field.payload)
                .map(|name| used_inputs.contains(&name))
                .unwrap_or(false)
        });
        graph_fields.extend(selected);
        field.payload = write_fields(&graph_fields);
    }
    Ok(write_fields(&model_fields))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_fields() {
        let fields = vec![
            Field {
                number: 1,
                wire: 0,
                payload: vec![11],
            },
            Field {
                number: 2,
                wire: 2,
                payload: b"hello".to_vec(),
            },
        ];
        let bytes = write_fields(&fields);
        let parsed = parse_fields(&bytes).expect("parse");
        assert_eq!(parsed.len(), 2);
        assert_eq!(parsed[1].payload, b"hello");
    }
}
