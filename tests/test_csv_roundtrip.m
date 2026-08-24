function cases = test_csv_roundtrip()
%TEST_CSV_ROUNDTRIP Portable CSV writer/reader (the table-class replacement).

    cases = [ makeCase('numeric and text round-trip exactly',   @basicRoundTrip)
              makeCase('NaN and Inf survive the round trip',    @specialValues)
              makeCase('quoted fields with commas survive',     @quoting)
              makeCase('header/column mismatch is rejected',    @shapeCheck)
              makeCase('full precision is preserved',           @precision) ];
end

function f = tmpFile()
    f = fullfile(tempdir(), sprintf('csvtest_%d.csv', round(rand()*1e9)));
end

function basicRoundTrip()
    f = tmpFile();
    headers = {'Algorithm', 'Env', 'Iterations', 'Score'};
    data = { 'a_star', 'env1', 85, 0.9312
             'dijkstra', 'env2', 168, 0.0507 };

    writeCsvTable(f, headers, data);
    [h2, d2] = readCsvTable(f);
    delete(f);

    assertTrue(isequal(h2, headers), 'headers did not round-trip');
    assertTrue(strcmp(d2{1,1}, 'a_star'), 'text column did not round-trip');
    assertClose(d2{1,3}, 85, 0, 'integer column');
    assertClose(d2{2,4}, 0.0507, 1e-12, 'float column');
end

function specialValues()
    f = tmpFile();
    writeCsvTable(f, {'A','B','C'}, {NaN, Inf, -Inf});
    [~, d] = readCsvTable(f);
    delete(f);

    assertTrue(isnan(d{1,1}), 'NaN did not survive');
    assertTrue(isinf(d{1,2}) && d{1,2} > 0, '+Inf did not survive');
    assertTrue(isinf(d{1,3}) && d{1,3} < 0, '-Inf did not survive');
end

function quoting()
    f = tmpFile();
    writeCsvTable(f, {'Name','Note'}, {'x', 'error: a, b and "c"'});
    [~, d] = readCsvTable(f);
    delete(f);

    assertTrue(strcmp(d{1,2}, 'error: a, b and "c"'), ...
               'quoted field became "%s"', d{1,2});
end

function shapeCheck()
    f = tmpFile();
    threw = false;
    try
        writeCsvTable(f, {'A','B'}, {1, 2, 3});
    catch
        threw = true;
    end
    if exist(f, 'file'), delete(f); end
    assertTrue(threw, 'mismatched header/column counts should raise');
end

function precision()
    f = tmpFile();
    v = 0.05070102030405;
    writeCsvTable(f, {'V'}, {v});
    [~, d] = readCsvTable(f);
    delete(f);

    assertClose(d{1,1}, v, 1e-15, 'full precision');
end
