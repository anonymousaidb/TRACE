# TSDMP - Discrete Spatiotemporal Indexing and Querying

TSDMP is a prototype system for indexing and querying large-scale discrete spatiotemporal data. It supports point clouds, trajectories, and meshes with unified modeling, out-of-core sampling, hierarchical index construction, and multi-type queries.

## Core Architecture

- Data model: `SpatioTemporalData` unifies `(x, y, z, time)` and uses `tid` to distinguish point cloud / trajectory / mesh, with extra attributes such as intensity, speed, and color. See `DSTdata.h`.
- Storage layer:
  - Raw and sampled data are written as binary blocks under `data_dir`.
  - Index structures are stored in PostgreSQL tables (see `DB_structure.h/.cpp`).
- Index layer:
  - Chunk-level Octree: spatially partitions data into chunks for coarse filtering. See `Oktree-Index.h/.cpp`.
  - Leaf-level KD-Tree: built inside Octree leaves for precise retrieval. See `Oktree-Index.h/.cpp` and `DB_structure.h/.cpp`.
- Compute layer: `OutOfCore` handles scanning, sampling, chunking, and index building. `query.h` provides range, intersection/difference, kNN, user queries, and similarity queries.

## Architecture Diagram (Simplified)

```text
            Input Data (ply / csv / obj)
                       |
                       v
                OutOfCore Scan
                       |
          +------------+------------+
          |                         |
          v                         v
   Bounds Stats / Chunking   Out-of-core Sampling
          |                         |
          +------------+------------+
                       |
                       v
               Chunk-level Octree
                       |
                       v
               Leaf-level KD-Tree
                       |
                       v
            PostgreSQL Index Tables
                       |
                       v
               Query Layer (query.h)
        Range / Intersect / Diff / kNN / Similarity
```

## Data Flow (Logic)

1. Scan input files (`ply/csv/obj`).
2. Compute spatial bounds and statistics for each file.
3. Distribute points into chunks using Morton indexing (out-of-core chunking).
4. Sample and generate sample files to control memory and index size.
5. Build Octree for each chunk, convert nodes, and write to the database.
6. Build KD-Tree for each Octree leaf and write to the database.
7. Query phase: filter by Octree, then refine with KD-Tree and time predicates.

## Directories and Scripts

- `db_scripts/`: database init and maintenance scripts (create/start/init/clean).
- `runconstruction.sh`: index build example (`--rebuild 1`).
- `runquery.sh`: query example (`--rebuild 0 --do_queries 1`).
- `make.sh`: build the program, output is `TSDMP`.

## Running Example

### 1. Configure Database

Edit `db_scripts/set_db_path.sh` to set database paths and connection info:

- `DB_PATH`, `DB_DATA_PATH`
- `PGUSER`, `PGHOST`, `PGPORT`, `PGDB`

Initialize and start the database:

```bash
cd db_scripts
./re_create_db.sh
./start_db_server.sh
```

### 2. Build

```bash
./make.sh
```

### 3. Build Index (Example)

```bash
./runconstruction.sh
```

Key parameters can be adjusted in `runconstruction.sh`, such as `--source-dir`, `--chunk-max-level`, `--max-point-per-leaf`.

### 4. Query Example

```bash
./runquery.sh
```

Query examples are in `main.cpp` and can be extended using the interfaces in `query.h`.

## Dependencies

- C++17 compiler
- Boost (thread pool / concurrency)
- PostgreSQL + libpqxx
- CMake (optional)

## Common Parameters

- `--source-dir`: input data directory (`ply/csv/obj`)
- `--data_dir`: temp data and cache directory
- `--rebuild`: rebuild index (`1` to rebuild)
- `--do_queries`: run query examples
- `--chunk-max-level`: chunk spatial depth
- `--octree-max-level`: octree depth inside chunk
- `--max-point-per-leaf`: max points per octree leaf
- `--sample_ratio`: sampling ratio

For the full parameter list, refer to `runconstruction.sh` and `runquery.sh`.
