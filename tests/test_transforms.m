function cases = test_transforms()
%TEST_TRANSFORMS Grid <-> world coordinate transforms.
%
%   The off-by-one between these two was the root cause of every planner
%   emitting a path shifted one full cell from the obstacles it had just
%   avoided. The round-trip test below makes that class of bug impossible
%   to reintroduce silently.

    cases = [ makeCase('gridToWorld places cell (1,1) on the origin', @originCell)
              makeCase('worldToGrid inverts gridToWorld exactly',     @roundTrip)
              makeCase('round-trip holds with a non-zero origin',     @roundTripOrigin)
              makeCase('worldToGrid clamps out-of-range positions',   @clamping)
              makeCase('row indexes x and col indexes y',             @axisOrder) ];
end

function originCell()
    assertClose(gridToWorld(1, 1, 5), [0 0], 1e-12, 'cell (1,1)');
    assertClose(gridToWorld(2, 1, 5), [5 0], 1e-12, 'cell (2,1)');
    assertClose(gridToWorld(1, 2, 5), [0 5], 1e-12, 'cell (1,2)');
end

function roundTrip()
    step = 5;
    for r = 1:20
        for c = 1:20
            w = gridToWorld(r, c, step);
            [rr, cc] = worldToGrid(w, step);
            assertTrue(rr == r && cc == c, ...
                'round trip failed at (%d,%d): got (%d,%d)', r, c, rr, cc);
        end
    end
end

function roundTripOrigin()
    step   = 2.5;
    origin = [-37.5, 12.5];
    for r = 1:15
        for c = 1:15
            w = gridToWorld(r, c, step, origin);
            [rr, cc] = worldToGrid(w, step, [], origin);
            assertTrue(rr == r && cc == c, ...
                'round trip failed at (%d,%d) with offset origin', r, c);
        end
    end
end

function clamping()
    [r, c] = worldToGrid([-500, -500], 5, [40 40]);
    assertTrue(r == 1 && c == 1, 'below-range position should clamp to (1,1)');

    [r, c] = worldToGrid([1e6, 1e6], 5, [40 40]);
    assertTrue(r == 40 && c == 40, 'above-range position should clamp to (40,40)');
end

function axisOrder()
    % A position displaced purely in x must change the ROW, not the column.
    [r0_, c0] = worldToGrid([0 0], 5);
    [r1, c1] = worldToGrid([50 0], 5);
    assertTrue(r1 > r0_ && c1 == c0, 'x displacement must move the row index');

    [r2, c2] = worldToGrid([0 50], 5);
    assertTrue(r2 == r0_ && c2 > c0, 'y displacement must move the column index');
end
