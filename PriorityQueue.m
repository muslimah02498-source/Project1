classdef PriorityQueue < handle
%PRIORITYQUEUE Binary min-heap over 2-element grid cells.
%
%   q = PriorityQueue();
%   q.insert([row col], priority);
%   [element, priority] = q.pop();
%   tf = q.isEmpty();
%   n  = q.count();
%   [element, priority] = q.peek();
%
%   Changes from the original, all of which the graph searches depend on:
%
%   1. pop() now returns the priority as well. Without it, callers could
%      not tell a stale heap entry from a current one, which is why every
%      search marked cells visited at INSERT time instead of at POP time.
%      That hack is what made A* and Dijkstra non-optimal: once a cell was
%      queued its cost could never be improved by a cheaper route found
%      later, so the `newGScore < gScore` tests were dead code.
%
%      With the priority available, callers use the standard lazy-deletion
%      pattern: push duplicates freely, and on pop skip any entry whose
%      recorded cost no longer matches the best known cost.
%
%   2. Ties break on insertion order, so results are reproducible instead
%      of depending on heap layout.
%
%   3. Priorities are validated. A NaN priority silently violated the heap
%      invariant before (NaN comparisons are false in both directions), so
%      the queue would return elements in arbitrary order with no error.
%
%   4. Storage is a numeric matrix rather than nested cell arrays, which
%      removes a large constant factor from every search.

    properties (Access = private)
        elements   % N-by-2 numeric, one row per entry
        priorities % N-by-1 numeric
        sequence   % N-by-1 insertion counter, used to break ties
        n          % number of live entries
        counter    % monotonically increasing insertion counter
    end

    methods
        function obj = PriorityQueue(capacity)
            if nargin < 1 || isempty(capacity)
                capacity = 64;
            end
            obj.elements   = zeros(capacity, 2);
            obj.priorities = zeros(capacity, 1);
            obj.sequence   = zeros(capacity, 1);
            obj.n          = 0;
            obj.counter    = 0;
        end

        function insert(obj, element, priority)
            if ~isscalar(priority) || ~isfinite(priority)
                error('PriorityQueue:badPriority', ...
                      'Priority must be a finite scalar (got %s).', ...
                      mat2str(priority));
            end

            if obj.n == size(obj.elements, 1)
                obj.grow();
            end

            obj.n = obj.n + 1;
            obj.counter = obj.counter + 1;

            obj.elements(obj.n, :) = element(:)';
            obj.priorities(obj.n)  = priority;
            obj.sequence(obj.n)    = obj.counter;

            obj.bubbleUp(obj.n);
        end

        function [element, priority] = pop(obj)
            if obj.n == 0
                error('PriorityQueue:empty', 'Priority queue is empty.');
            end

            element  = obj.elements(1, :);
            priority = obj.priorities(1);

            obj.elements(1, :) = obj.elements(obj.n, :);
            obj.priorities(1)  = obj.priorities(obj.n);
            obj.sequence(1)    = obj.sequence(obj.n);
            obj.n = obj.n - 1;

            if obj.n > 0
                obj.bubbleDown(1);
            end
        end

        function [element, priority] = peek(obj)
            if obj.n == 0
                error('PriorityQueue:empty', 'Priority queue is empty.');
            end
            element  = obj.elements(1, :);
            priority = obj.priorities(1);
        end

        function tf = isEmpty(obj)
            tf = (obj.n == 0);
        end

        function c = count(obj)
            c = obj.n;
        end
    end

    methods (Access = private)
        function grow(obj)
            obj.elements   = [obj.elements;   zeros(size(obj.elements))];
            obj.priorities = [obj.priorities; zeros(size(obj.priorities))];
            obj.sequence   = [obj.sequence;   zeros(size(obj.sequence))];
        end

        function tf = lessThan(obj, a, b)
            % Strict ordering: priority first, insertion order as tie-break.
            if obj.priorities(a) < obj.priorities(b)
                tf = true;
            elseif obj.priorities(a) > obj.priorities(b)
                tf = false;
            else
                tf = obj.sequence(a) < obj.sequence(b);
            end
        end

        function swap(obj, i, j)
            tmpE = obj.elements(i, :);
            obj.elements(i, :) = obj.elements(j, :);
            obj.elements(j, :) = tmpE;

            tmpP = obj.priorities(i);
            obj.priorities(i) = obj.priorities(j);
            obj.priorities(j) = tmpP;

            tmpS = obj.sequence(i);
            obj.sequence(i) = obj.sequence(j);
            obj.sequence(j) = tmpS;
        end

        function bubbleUp(obj, index)
            while index > 1
                parentIndex = floor(index / 2);
                if ~obj.lessThan(index, parentIndex)
                    break;
                end
                obj.swap(index, parentIndex);
                index = parentIndex;
            end
        end

        function bubbleDown(obj, index)
            while true
                left  = 2 * index;
                right = 2 * index + 1;
                smallest = index;

                if left <= obj.n && obj.lessThan(left, smallest)
                    smallest = left;
                end
                if right <= obj.n && obj.lessThan(right, smallest)
                    smallest = right;
                end
                if smallest == index
                    break;
                end

                obj.swap(index, smallest);
                index = smallest;
            end
        end
    end
end
