function cases = test_priority_queue()
%TEST_PRIORITY_QUEUE Heap ordering, tie-breaking and validation.

    cases = [ makeCase('pops in ascending priority order',        @ordering)
              makeCase('pop returns the priority as well',        @returnsPriority)
              makeCase('random inserts still pop in order',       @randomOrder)
              makeCase('equal priorities break on insert order',  @tieBreak)
              makeCase('rejects NaN and Inf priorities',          @rejectsBadPriority)
              makeCase('empty pop raises, isEmpty tracks state',  @emptyBehaviour) ];
end

function ordering()
    q = PriorityQueue();
    q.insert([1 1], 5);
    q.insert([2 2], 1);
    q.insert([3 3], 3);

    assertClose(q.pop(), [2 2], 0, 'first pop');
    assertClose(q.pop(), [3 3], 0, 'second pop');
    assertClose(q.pop(), [1 1], 0, 'third pop');
    assertTrue(q.isEmpty(), 'queue should be empty');
end

function returnsPriority()
    % Without this, callers cannot detect stale heap entries, which is why
    % the searches marked cells visited at insert time and lost optimality.
    q = PriorityQueue();
    q.insert([4 7], 2.5);
    [e, p] = q.pop();
    assertClose(e, [4 7], 0, 'element');
    assertClose(p, 2.5, 1e-12, 'priority');
end

function randomOrder()
    % A fixed pseudo-random permutation, so the test needs no RNG seeding
    % and behaves identically in MATLAB and Octave.
    n = 200;
    pri = mod((1:n)' * 97, 101) + mod((1:n)' * 13, 7) / 10;

    q = PriorityQueue();
    for i = 1:n
        q.insert([i, i], pri(i));
    end

    last = -Inf;
    for i = 1:n
        [~, p] = q.pop();
        assertTrue(p >= last - 1e-12, ...
            'heap returned %.6f after %.6f', p, last);
        last = p;
    end
    assertTrue(q.isEmpty(), 'queue should be drained');
end

function tieBreak()
    q = PriorityQueue();
    q.insert([1 0], 7);
    q.insert([2 0], 7);
    q.insert([3 0], 7);

    assertClose(q.pop(), [1 0], 0, 'first of equal priorities');
    assertClose(q.pop(), [2 0], 0, 'second of equal priorities');
    assertClose(q.pop(), [3 0], 0, 'third of equal priorities');
end

function rejectsBadPriority()
    % A NaN priority silently corrupted the heap invariant before, since
    % NaN comparisons are false in both directions.
    q = PriorityQueue();

    threw = false;
    try
        q.insert([1 1], NaN);
    catch
        threw = true;
    end
    assertTrue(threw, 'NaN priority should raise');

    threw = false;
    try
        q.insert([1 1], Inf);
    catch
        threw = true;
    end
    assertTrue(threw, 'Inf priority should raise');
end

function emptyBehaviour()
    q = PriorityQueue();
    assertTrue(q.isEmpty(), 'new queue should be empty');
    assertTrue(q.count() == 0, 'new queue count should be 0');

    threw = false;
    try
        q.pop();
    catch
        threw = true;
    end
    assertTrue(threw, 'popping an empty queue should raise');

    q.insert([1 1], 1);
    assertTrue(~q.isEmpty(), 'queue should be non-empty after insert');
    assertTrue(q.count() == 1, 'count should be 1');
end
