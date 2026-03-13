#!/bin/bash

sh make.sh
cd db_scripts/
./re_create_db.sh
cd ..

cmd="./TSDMP \
--max_file_num 400 \
--data_dir ./data_buffer \
--max_concurrent_tasks_for_read_bound_task 160 \
--max_concurrent_tasks_for_count_task 160 \
--thread-pool-size 100 \
--tran_data_to_db_thread_pool_size 25 \
--connection-pool-size 160 \
--max-file-size 500000000 \
--max_concurrent_task_across_chunk 64 \
--max_concurrent_task_inside_chunk 4 \
--rebuild 1 \
--dbname mydb \
--username myuser \
--host 127.0.0.1 \
--port 12369 \
--password mypassword \
--source-dir ./plydata \
--chunk-max-level 6 \
--max-point-per-chunk 100000 \
--octree-max-level 12 \
--sample_ratio 0.1 \
--delete_original_files 0 \
--delete_files 0 \
--do_queries 0 \
--max-point-per-leaf 400"


cmd="$cmd $@"

echo cmd
eval $cmd
