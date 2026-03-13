#!/bin/bash

source ./set_db_path.sh

$DB_PATH/bin/psql -U "$PGUSER" -h "$PGHOST" -p "$PGPORT" -d "$PGDB" <<EOF
DO \$\$
DECLARE
    obj_oid oid;
BEGIN
    FOR obj_oid IN
        SELECT oid FROM pg_largeobject_metadata
    LOOP
        DELETE FROM pg_largeobject WHERE loid = obj_oid;
        DELETE FROM pg_largeobject_metadata WHERE oid = obj_oid;
    END LOOP;
END \$\$;
EOF

echo "已清除所有大对象及相关元数据。"
