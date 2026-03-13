#!/bin/bash

source ./set_db_path.sh

PGUSER="postgres"
PGHOST="127.0.0.1"
PGPORT="5433"
PGDB="mydb"

$DB_PATH/bin/psql -U "$PGUSER" -h "$PGHOST" -p "$PGPORT" -d "$PGDB" -t -c "SELECT oid FROM pg_largeobject_metadata" | \
    xargs -P 8 -I {} $DB_PATH/bin/psql -U "$PGUSER" -h "$PGHOST" -p "$PGPORT" -d "$PGDB" -c "DELETE FROM pg_largeobject WHERE loid = {}; DELETE FROM pg_largeobject_metadata WHERE oid = {};"
echo "已清除所有大对象及相关元数据。"
